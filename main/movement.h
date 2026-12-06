#ifndef MOVEMENT_H
#define MOVEMENT_H

#include "open_interface.h"
#include <math.h>


// Struct to store a position
typedef struct {
	double a;	// Angular Heading 	(degrees)
	double x;	// X position		(mm)
	double y;	// Y position		(mm)
} Pos_t;


// Enum to store what state the movement is in
typedef enum MoveState {
	MS_STOP = 0, 		
	MS_ACCEL = 1, 
	MS_CRUISE = 2, 
	MS_DECEL = 3, 
	MS_CREEP = 4,
	MS_SPIN = 5
} STATE;

typedef enum AvoidState {
	AS_NONE,
	AS_AVOID_LEFT,
	AS_AVOID_RIGHT,
	AS_AVOID
} AvoidState_t;

typedef enum AvoidPhase {
	AP_BACK, 		
	AP_TURN1, 
	AP_SIDE_MOVE, 
	AP_TURN2, 
	AP_FORWARD
} AvoidPhase_t;


/**
 * Initialize Movement
 * Expects oi_init to already have been called on the interface
 * @param interface
 */
void move_init(oi_t **interface);

/**
 * Movement Update
 * @brief Main update method for all movement of the cyBot. Call AS MUCH AS POSSIBLE
 * @pre move_init() must have been called
 */
void move_update();

/**
 * @brief Block until the cybot has arrived at the target position
 * @pre move_init() must have been called
 */
void move_block();


/**
 * @brief Set Target Position and Angle
 * @param x
 * @param y
 * @param a
 */
void move_set_target(double x, double y, double a);

/**
 * @brief Set Target Angle
 * @param a
 */
void move_set_target_angle(double a);

/**
 * @brief Set Target Position
 * The target angle is set to the direction of travel so we don't spin back around once we get there
 * 
 * @param x
 * @param y
 */
void move_set_target_position(double x, double y);

/**
 * @brief Move forward
 * @param mm
 */
void move_forward(double mm);

/**
 * @brief Move Backward
 * @brief Only for backing away from a bump or cliff, every other move drives forward so the front sensors can see
 * @param mm
 */
void move_backward(double mm);

/**
 * @brief Turn clockwise
 * @param degrees
 */
void move_turn_cw(double degrees);

/**
 * @brief Turn Counter-clockwise
 * @param degrees
 */
void move_turn_ccw(double degrees);

/**
 * @brief Turn to relative degrees
 * @param degrees 
 */
void move_turn_rel(double degrees);

/**
 * @name Move Abort
 * @brief Stops the cyBot and sets the target position to the current position
 */
void move_abort();

/**
 * @name Move Resume
 * @brief Resumes movement to whatever the saved_pos
 * @pre Only call after a call to move_abort
 */
void move_resume();

/**
 * @brief Get the target pos object
 * 
 * @return Pos_t  tar_pos
 */
Pos_t move_get_target_pos();

/**
 * @brief Get the current pos object
 * 
 * @return Pos_t cur_pos
 */
Pos_t move_get_current_pos();

/**
 * @brief Get Move State
 * 
 * @return STATE 
 */
STATE move_get_state();


#endif
