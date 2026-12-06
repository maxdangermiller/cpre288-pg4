/**
 * @file movement.c
 * @authors Max Miller, Miles Davis
 * @brief This file manages all movement for the cyBot
 * @version 1.0
 * @date 12-2-2026
 * 
 */
#include "movement.h"
#include "uart.h"
#include <stdio.h>

#define DIS_CALIBRATION 1.0		// Calibration macro for the distance
#define ANG_CALIBRATION 1.0		// Calibration macro for rotation

#define POS_PRECISION 10		// mm, how close counts as "there"
#define ANG_PRECISION 2.0		// degrees, how close a spin needs to get before stopping
#define FINE_DIST 20.0			// mm, inside this we stop steering and only care about distance along our heading
#define FACE_MARGIN 3.0			// degrees, max heading error allowed to start moving
#define DRIVE_MARGIN 10.0		// degrees, max heading error while moving before we stop and re-spin
#define LOOKAHEAD 8				// number of updates ahead to look when deciding to slow down

#define MAX_SPEED 150			// Maximum speed the cyBot is allowed to travel when moving 	(mm/s)
#define MIN_SPEED 20			// Minimum speed the cyBot is allowed to travel when moving 	(mm/s)
#define POS_ACCEL 20			// Acceleration for moving forward/backward 					(mm/s)
#define Kp 4.0					// Steering correction (mm/s per degree of heading error)		(mm/(s*degree))

#define MAX_ROT_SPEED 100		// Maximum speed the cyBot is allowed to travel when rotating 	(mm/s)
#define MIN_ROT_SPEED 20		// Minimum speed the cyBot is allowed to travel when rotating 	(mm/s)
#define ROT_ACCEL 10			// Acceleration for rotation 									(mm/s)
#define ROT_Kp 4.0				// Spin speed (mm/s per degree of heading error)				(mm/(s*degree))


/**
 * cur_pos: Current Position
 * tar_pos: Target Position
 * change: Change in position between updates
 * saved_pos: Saved target position while avoiding
 */
static Pos_t cur_pos, tar_pos, change, saved_pos;

static STATE move_state;			// Current state
static AvoidState_t avoid_state;	// Store the current state of avoiding a bumped object
static AvoidPhase_t avoid_phase;	// Store the phase in moving to avoid bumped object @deprecated


static int initialized = 0;			// Store if the movement file has already been initialized.
static oi_t *cyBot;					// Store cyBot reference
static int cur_speed;				// Current wheel speed (mm/s), always positive
static int move_dir;				// Direction of the current move: 1 forward, -1 backward
static double dist_change;			// Distance (mm) traveled since the last update
static int backing_up;				// 1 while backing away from a bump or cliff


// Internal methods (see method implementations for specifics)
static double cur_ang_rad();
static double tar_ang_rad();
static double norm_ang(double angle);
static double dist_left();
static double dist_along();
static double dist_to_go();
static double face_angle();
static int get_direction();
static int is_moving();
static int arrived();
static int is_facing();
static int is_at_angle();
static int getting_close();
static void start_movement();
static void handle_movement();
static void spin(double target);
static void halt();
static int handle_avoid();


// Since this file is so large and has been developed since lab 6, 
// we use regions to keep organized in VS code
// This will throw a warning in CCS, but you can just ignore it
#pragma region Base_User_Functions

/**
 * Initialize Movement
 * Expects oi_init to already have been called on the interface
 * @param interface
 */
void move_init(oi_t **interface) {
	static int initialized = 0;
	
	// Refuse to initialize twice.
	if (initialized)
		return;
	
	// Set the interface's pointer to be what the open interface module allocates for it
	*interface = oi_alloc();

	// Initialize the open interface communication for the CyBot
	oi_init(*interface);

	// Set the internal reference to the CyBot to the allocated interface
	cyBot = *interface;

	// Stop the motion if it's moving
	oi_setWheels(0, 0);

	// Clear any data by calling the open inteface update method
	oi_update(cyBot);

	// Set the motor calibration to the default
	oi_setMotorCalibration(1.0, 1.0);

	// Reset the current position var
	cur_pos.a = 0;
	cur_pos.x = 0;
	cur_pos.y = 0;

	// Reset the target position var
	tar_pos.a = 0;
	tar_pos.x = 0;
	tar_pos.y = 0;

	// Reset the avoid saved position var
	saved_pos.a = 0;
	saved_pos.x = 0;
	saved_pos.y = 0;

	move_state = MS_STOP;		// Set the move state to stop
	cur_speed = 0;				// Set the current speed to zero
	move_dir = 1;				// Set move direction to forward
	dist_change = 0;			// Set the change to zero
	backing_up = 0;				// Set the backing up flag to false
	initialized = 1;			// Set the initialized flag to true
}

/**
 * Movement Update
 * @brief Main update method for all movement of the cyBot. Call AS MUCH AS POSSIBLE
 * @pre move_init() must have been called
 */
void move_update() {
	// If we haven't setup the CyBot, we can't update
	if (!initialized)
		return;

	oi_update(cyBot);

	change.a = cyBot->angle * ANG_CALIBRATION;			// Set change in rotation
	cur_pos.a += change.a;								// Update global angle

	dist_change = cyBot->distance * DIS_CALIBRATION;	// Set distance traveled
	change.x = dist_change * cos(cur_ang_rad());		// Set change in x position
	change.y = dist_change * sin(cur_ang_rad());		// Set change in y position

	cur_pos.x += change.x;								// Update global x position
	cur_pos.y += change.y;								// Update global y position

	// Check bump sensors
	handle_avoid();

	// Done backing up, so go back to only driving forward
	if (backing_up && arrived()) {
		backing_up = 0;
	}

	/**
	 * Steps:
	 * Are we at the target position?
	 * 		If no: are we facing the point (or close enough that it doesn't matter)?
	 * 			If yes: start moving, or keep moving if we already are
	 * 			If no: if we're driving, stop. We'll fix it on the next one bois
	 * 			       otherwise start/continue spin to face the point
	 * 		If yes: are we at the target angle?
	 * 			If no: stop if driving, then start/continue spin to the target angle
	 * 			If yes: stop
	 */
	if (!arrived()) {

		if (is_facing()) {
			if (is_moving()) {
				handle_movement();
			}
			else {
				start_movement();
			}
		}
		else if (is_moving()) {
			halt();
		}
		else {
			spin(face_angle());
		}
	}
	else if (!is_at_angle()) {
		if (is_moving()) {
			halt();
		}
		else {
			spin(tar_pos.a);
		}
	}
	else {
		halt();
	}

	// If there has been movement, then send an update to The Conductor
	if (dist_change > 0.5 || move_state != MS_STOP) {
		uart_sendAutoMove(cur_pos);
	}
}


/**
 * @brief Block until the cybot has arrived at the target position
 * @pre move_init() must have been called
 */
void move_block() {
	// If we haven't setup the CyBot, we can't update
	if (!initialized)
		return;

	// Call twice for the same reason we call three times in the loop, 
	// to ensure that it is actually ready to stop and not in between states.
	move_update();
	move_update();

	// Loop until we have stopped
	while (move_state != MS_STOP) {
		// Because when it transitions between rotating and moveing or vice-versa
		// It reaches MS_STOP for a single call before it switches to the other operation
		// So we call it three times here to confirm that it really is stopped before we evaluate the state.
		move_update();
		move_update();
		move_update();
	}
}

#pragma endregion


#pragma region Internal_Movement_Helpers
/**
 * Straight line distance (mm) to the target
 * @internal
 */
static double dist_left() {
	double m_x = tar_pos.x - cur_pos.x;			// Distance to move in the x direction
	double m_y = tar_pos.y - cur_pos.y;			// Distance to move in the y direction
	return sqrt(m_x*m_x + m_y*m_y);				// Distance to move along the hypotenuse
}


/**
 * Distance (mm) to the target projected onto our current heading.
 * @internal
 * 
 * @returns Positive if the target is ahead, negative if it is behind
 */
static double dist_along() {
	// Uses trig to determine the signed distance between the target and current positions
	double m_x = tar_pos.x - cur_pos.x;
	double m_y = tar_pos.y - cur_pos.y;
	return m_x * cos(cur_ang_rad()) + m_y * sin(cur_ang_rad());
}


/**
 * Distance (mm) we still need to drive.
 * When we're close, the angle to the target gets noisy, so only count the distance along our heading
 * @internal
 * 
 * @returns distance left along path in mm
 */
static double dist_to_go() {
	if (dist_left() <= FINE_DIST) {
		return fabs(dist_along());
	}
	return dist_left();
}


/**
 * Angle (degrees) the CyBot needs to face to drive to the target, taking direction into account
 * @internal
 */
static double face_angle() {
	// Finds the needed change in angle to point the right way. 
	double a = atan2(tar_pos.y - cur_pos.y, tar_pos.x - cur_pos.x) * (180.0 / M_PI);

	// If we're backing up, the back of the cyBot faces the target,
	// unless get direction tells the bot to face forward, 
	// which is desired to prevent backing into a border or hole
	if (get_direction() < 0) {
		a += 180.0;
	}

	return a;
}


/**
 * Which way to drive to get to the target
 * @internal
 * 
 * @returns 1 for forward, -1 for backward
 */
static int get_direction() {
	// Close to the target, just go whichever way along our heading gets us there (backing up to fix an overshoot is fine)
	if (dist_left() <= FINE_DIST) {
		return dist_along() < 0.0 ? -1 : 1;
	}

	// Traveling somewhere new, always drive forward so the scanner, bumpers, and cliff sensors (all on the front) can see what's coming
	if (!backing_up) {
		return 1;
	}

	// If the target is behind the cyBot (more than 90 degrees off), then back up to it
	double a = atan2(tar_pos.y - cur_pos.y, tar_pos.x - cur_pos.x) * (180.0 / M_PI);
	
	// If the difference is greater than 90 degrees 
	// it means we need to have a negative rotation
	if (fabs(norm_ang(a - cur_pos.a)) > 90.0) {
		return -1;
	}

	return 1;
}


/**
 * Are we currently driving (not stopped or spinning)
 * @internal
 */
static int is_moving() {
	return move_state != MS_STOP && move_state != MS_SPIN;
}


/**
 * Are we at the target position, or going to be by the next update
 * @internal
 */
static int arrived() {
	return dist_to_go() - fabs(dist_change) <= POS_PRECISION;
}


/**
 * Are we facing the target position (or the back of the cyBot is if backing up)
 * @internal
 */
static int is_facing() {
	// Close enough that we don't steer anymore, so we're always "facing"
	if (dist_left() <= FINE_DIST) {
		return 1;
	}

	// Allow more error once we're already moving so we don't keep stopping to re-spin
	double margin = is_moving() ? DRIVE_MARGIN : FACE_MARGIN;

	return fabs(norm_ang(face_angle() - cur_pos.a)) <= margin;
}


/**
 * Are we at the target angle
 * @internal
 */
static int is_at_angle() {
	return fabs(norm_ang(tar_pos.a - cur_pos.a)) <= FACE_MARGIN;
}


/**
 * Are we going to be there within the next LOOKAHEAD updates
 * @internal
 */
static int getting_close() {
	return dist_to_go() - LOOKAHEAD * fabs(dist_change) <= POS_PRECISION;
}


/**
 * Start Movement
 * @brief Sets the current speed, puts in acceleration state, starts the wheels
 * @internal
 * 
 */
static void start_movement() {
	move_dir = get_direction();

	if (cur_speed < MIN_SPEED) {
		cur_speed = MIN_SPEED;
		oi_setWheels(move_dir * cur_speed, move_dir * cur_speed);
	}
	move_state = MS_ACCEL;
}


/**
 * @name Handle Movement
 * @brief Internal helper function to handle acceleration and deceleration of the bot along the target path
 * @internal
 * 
 */
static void handle_movement() {

	// Get the direction we are currently going.
	// Will almost always be forward (positive) unless the backward flag is true or we've overshot.
	int dir = get_direction();

	// If we overshot and need to go the other way, stop. We'll start back up next update
	if (dir != move_dir) {
		halt();
		return;
	}

	// If we are accelerating or cruising but we're getting close, start decelerating
	if ((move_state == MS_ACCEL || move_state == MS_CRUISE) && getting_close()) {
		move_state = MS_DECEL;
	}

	// Handle Acceleration and Deceleration
	switch (move_state) {
		case MS_ACCEL:
			if (cur_speed < MAX_SPEED) {
				cur_speed += POS_ACCEL;
			}

			if (cur_speed >= MAX_SPEED) {
				cur_speed = MAX_SPEED;
				move_state = MS_CRUISE;
			}
			break;

		case MS_DECEL:
			if (cur_speed > MIN_SPEED) {
				cur_speed -= POS_ACCEL;
			}

			if (cur_speed <= MIN_SPEED) {
				cur_speed = MIN_SPEED;
				move_state = MS_CREEP;
			}
			break;

		default:
			// CRUISE and CREEP hold their speed
			break;
	}

	// Steer back towards the target. Skip it when close since the angle to the target gets noisy
	double error = 0.0;
	if (dist_left() > FINE_DIST) {
		// This is a basic PID control algorithm
		// Derived from https://medium.com/@soham.phanse/a-simple-pid-controller-in-c-0570277a989a
		error = norm_ang(face_angle() - cur_pos.a) * Kp;
	}

	// oi_setWheels takes (right, left). Positive error means turn ccw, so speed up the right wheel
	oi_setWheels((int)(dir * cur_speed + error), (int)(dir * cur_speed - error));

}


/**
 * @brief Spin in place towards an angle
 * @param target angle in degrees
 * 
 * @internal
 */
static void spin(double target) {

	double error = norm_ang(target - cur_pos.a);

	// If we are going to be there by the next update, go ahead and stop
	if (fabs(error) - fabs(change.a) <= ANG_PRECISION) {
		halt();
		return;
	}

	// Positive error is counter-clockwise
	int dir = error > 0 ? 1 : -1;

	// Slow down as we get close to the angle
	// This is a basic PID control algorithm
	// Derived from https://medium.com/@soham.phanse/a-simple-pid-controller-in-c-0570277a989a
	int tar_speed = (int)(fabs(error) * ROT_Kp);

	// If the target rotation speed is less than the minimum speed, then set it to the minimum.
	if (tar_speed < MIN_ROT_SPEED) {
		tar_speed = MIN_ROT_SPEED;
	}
	// If the target rotation speed is greater than the maximum speed, then set it to the maximum.
	if (tar_speed > MAX_ROT_SPEED) {
		tar_speed = MAX_ROT_SPEED;
	}

	// If the state is not already in SPIN it means we need to start spinning
	if (move_state != MS_SPIN) {
		move_state = MS_SPIN;			// Sets the state to MS_SPIN
		cur_speed = MIN_ROT_SPEED;		// Starts rotating at the minium speed
	}
	// Else if we still can accelerate and be within target speed, then do so.
	else if (cur_speed + ROT_ACCEL < tar_speed) {
		cur_speed += ROT_ACCEL;
	}
	// Otherwise just set the speed to target speed
	else {
		cur_speed = tar_speed;
	}

	// oi_setWheels takes (right, left). Counter-clockwise means right wheel forward
	oi_setWheels(dir * cur_speed, -dir * cur_speed);

}


/**
 * @brief Stop the wheels
 * @internal
 */
static void halt() {
	// If we aren't already stopped, stop.
	if (move_state != MS_STOP) {
		oi_setWheels(0, 0);
	}

	// Reset state vars for speed and state
	cur_speed = 0;
	move_state = MS_STOP;
}

#pragma endregion


#pragma region Avoid


/**
 * @brief Handle a bump event
 * @internal
 * 
 * @returns 1 if we need to start avoiding, -1 if we just got done avoiding, and 0 if there's no event
 */
static int handle_avoid() {
	char bump = ((cyBot->bumpLeft & 1) * 0x01) + ((cyBot->bumpRight & 1) * 0x02);

	if (bump && avoid_state == AS_NONE) {
		avoid_state = AS_AVOID;
		move_abort();
		move_backward(20);


		uart_sendObst(bump, cur_pos);

		return 1;
	}
	else if (!bump && avoid_state != AS_NONE) {
		avoid_state = AS_NONE;
		return -1;
	}
	return 0;
}


#pragma endregion


#pragma region User_CTRL_Functions
/**
 * @brief Set Target Position and Angle
 * @param x
 * @param y
 * @param a
 */
void move_set_target(double x, double y, double a) {
	backing_up = 0;
	tar_pos.x = x;
	tar_pos.y = y;
	tar_pos.a = a;
	start_movement();
}


/**
 * @brief Set Target Angle
 * @param a
 */
void move_set_target_angle(double a) {
	backing_up = 0;
	tar_pos.a = a;
	spin(tar_pos.a);
}


/**
 * @brief Set Target Position
 * The target angle is set to the direction of travel so we don't spin back around once we get there
 * 
 * @param x
 * @param y
 */
void move_set_target_position(double x, double y) {
	backing_up = 0;

	// If the x and y are changing
	if (x != tar_pos.x || y != tar_pos.y) {
		// Then find the angle we need to get there
		tar_pos.a = atan2(y - tar_pos.y, x - tar_pos.x) * (180.0 / M_PI);
	}
	tar_pos.x = x;
	tar_pos.y = y;
	start_movement();
}


/**
 * @brief Move forward
 * @param mm
 */
void move_forward(double mm) {
	backing_up = 0;
	tar_pos.x += mm * cos(tar_ang_rad());
	tar_pos.y += mm * sin(tar_ang_rad());
	start_movement();
}


/**
 * @brief Move Backward
 * @brief Only for backing away from a bump or cliff, every other move drives forward so the front sensors can see
 * @param mm
 */
void move_backward(double mm) {
	backing_up = 1;
	tar_pos.x -= mm * cos(tar_ang_rad());
	tar_pos.y -= mm * sin(tar_ang_rad());
	start_movement();
}


/**
 * @brief Turn clockwise
 * @param degrees
 */
void move_turn_cw(double degrees) {
	backing_up = 0;
	tar_pos.a -= degrees;
	spin(tar_pos.a);
}


/**
 * @brief Turn Counter-clockwise
 * @param degrees
 */
void move_turn_ccw(double degrees) {
	backing_up = 0;
	tar_pos.a += degrees;
	spin(tar_pos.a);
}


/**
 * @brief Turn to relative degrees
 * @param degrees 
 */
void move_turn_rel(double degrees) {
	backing_up = 0;
	tar_pos.a += degrees;
	spin(tar_pos.a);
}


/**
 * @name Move Abort
 * @brief Stops the cyBot and sets the target position to the current position
 */
void move_abort() {
	halt();
	saved_pos = tar_pos;
	tar_pos = cur_pos;

	avoid_state = AS_NONE;
	backing_up = 0;
}


/**
 * @name Move Resume
 * @brief Resumes movement to whatever the saved_pos
 * @pre Only call after a call to move_abort
 */
void move_resume() {
	tar_pos = saved_pos;
}


/**
 * @brief Get the target pos object
 * 
 * @return Pos_t  tar_pos
 */
Pos_t move_get_target_pos() {
	return tar_pos;
}


/**
 * @brief Get the current pos object
 * 
 * @return Pos_t cur_pos
 */
Pos_t move_get_current_pos() {
	return cur_pos;
}


/**
 * @brief Get Move State
 * 
 * @return STATE 
 */
STATE move_get_state() {
	return move_state;
}


#pragma endregion


#pragma region Trig_Conversions

/**
 * @brief Current angle in radians
 * @internal
 */
static double cur_ang_rad() {
	return cur_pos.a * (M_PI / 180.0);
}


/**
 * @brief Target angle in radians
 * @internal
 */
static double tar_ang_rad() {
	return tar_pos.a * (M_PI / 180.0);
}


/**
 * @brief Normalize an angle in degrees to [-180, 180)
 * @internal
 */
static double norm_ang(double angle) {
    angle = fmod(angle, 360.0);

    // Force it into the range [0, 360) if it's negative
    if (angle < 0) {
        angle += 360.0;
    }

    // Shift it down to the range [-180, 180)
    if (angle >= 180.0) {
        angle -= 360.0;
    }

    return angle;
}

#pragma endregion
