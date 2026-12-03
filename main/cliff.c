#include "cliff.h"
#include "lcd.h"
#include "uart.h"
#include "movement.h"
#include <stdio.h>
#include <math.h>

// threshold for detecting black and while tape (holes and outside boundaries)
#define BLACK_THRESHOLD 100
#define WHITE_THRESHOLD 2600

//Distance from the center of the CyBot to each cliff sensor (mm) 
#define LEFT_DISTANCE 160.0 
#define FRONT_LEFT_DISTANCE 140.0
#define FRONT_RIGHT_DISTANCE 140.0
#define RIGHT_DISTANCE 160.0

// Sensor angles measured in relation to the horizontal diameter of the CyBot
// Converted to angles relative to the CyBots forward direction (x)
#define LEFT_ANGLE 80.0 						//  80 degrees from cybot's absolute heading
#define FRONT_LEFT_ANGLE 10.0 					//  10 degrees from cybot's absolute heading
#define FRONT_RIGHT_ANGLE -10.0 				// -10 degrees from cybot's absolute heading
#define RIGHT_ANGLE -80.0 						// -80 degrees from cybot's absolute heading

// Define bitmasks for each sensor to use in cliff_update
#define CLIFF_LEFT_BM			0b11000000
#define CLIFF_FRONT_LEFT_BM		0b00110000
#define CLIFF_FRONT_RIGHT_BM	0b00001100
#define CLIFF_RIGHT_BM			0b00000011

// Define the bit shift magnitudes for each sensor to use in cliff_update
#define CLIFF_LEFT_SHIFT		0x6
#define CLIFF_FRONT_LEFT_SHIFT	0x4
#define CLIFF_FRONT_RIGHT_SHIFT	0x2
#define CLIFF_RIGHT_SHIFT		0x0


// Static var to store the cybot pointer
static oi_t* cyBot;

// Functional Prototypes
static char get_border(uint16_t sensor);
static Pos_t get_border_pos(char sensor_num);


/**
 * @brief Initialize the cliff sensors
 * 
 * @param cyBotPtr pointer to active open interface instance
 */
void cliff_init(oi_t *cyBotPtr) {
	// Sets the internal pointer
	cyBot = cyBotPtr;
}


/**
 * @brief Update the cliff sensors. Call as frequently as possible
 * 
 * @pre cliff_init() has been called with a valid OI pointer
 */
void cliff_update()  {
	/*
		Create a function that detects if the cybot is on a boundary
		pull data from the cliff boundaries 
		while the boundaries are triggered the function needs to collect the following data: 
			integer 1 if white 
			integer 2 if black
			x and y coordinates in relation to the cybot's staring location as the origin
	*/ 

	// Define the state var to store the current border value of each sensor
	char state = 0b00000000;

	state += get_border(cyBot->cliffLeftSignal) 		<< CLIFF_LEFT_SHIFT;		// Bits 6 & 7 represent the left sensor
	state += get_border(cyBot->cliffFrontLeftSignal) 	<< CLIFF_FRONT_LEFT_SHIFT;	// Bits 4 & 5 represent the left sensor
	state += get_border(cyBot->cliffFrontRightSignal) 	<< CLIFF_FRONT_RIGHT_SHIFT;	// Bits 2 & 3 represent the left sensor
	state += get_border(cyBot->cliffRightSignal) 		<< CLIFF_FRONT_RIGHT_BM;	// Bits 0 & 1 represent the left sensor

	// If state is zero, that means no borders were triggered so return
	if (!state)
		return;

	// Abort the current movement
	move_abort();
	
	// If the cliff is on the left sensor
	if (state & CLIFF_LEFT_BM) {
		// Send the border command to the Conductor 
		// with the state of the left cliff sensor and it's absolute position
		uart_sendBorder((state & CLIFF_LEFT_BM) >> CLIFF_LEFT_SHIFT, get_border_pos(0x00));

		// Tell the CyBot to turn 180 degrees from where the sensor picked up the border
		move_turn_rel(LEFT_ANGLE + 180);
	}

	// If the cliff is on the front left sensor
	else if (state & CLIFF_FRONT_LEFT_BM) {
		// Send the border command to the Conductor 
		// with the state of the front left cliff sensor and it's absolute position
		uart_sendBorder((state & CLIFF_FRONT_LEFT_BM) >> CLIFF_FRONT_LEFT_SHIFT, get_border_pos(0x01));

		// Tell the CyBot to turn 180 degrees from where the sensor picked up the border
		move_turn_rel(FRONT_LEFT_ANGLE + 180);
	}

	// If the cliff is on the front right sensor
	else if (state & CLIFF_FRONT_RIGHT_BM) {
		// Send the border command to the Conductor 
		// with the state of the front right cliff sensor and it's absolute position
		uart_sendBorder((state & CLIFF_FRONT_RIGHT_BM) >> CLIFF_FRONT_RIGHT_SHIFT, get_border_pos(0x02));

		// Tell the CyBot to turn 180 degrees from where the sensor picked up the border
		move_turn_rel(FRONT_RIGHT_ANGLE + 180);
	}

	// If the cliff is on the right sensor
	else if (state & CLIFF_RIGHT_BM) {
		// Send the border command to the Conductor 
		// with the state of the right cliff sensor and it's absolute position
		uart_sendBorder((state & CLIFF_RIGHT_BM) >> CLIFF_RIGHT_SHIFT, get_border_pos(0x03));

		// Tell the CyBot to turn 180 degrees from where the sensor picked up the border
		move_turn_rel(RIGHT_ANGLE + 180);
	}

	// Rotate to the position until it has reached it's target
	move_block();

	// Then set the target to be 50mm from the current position
	move_forward(50);
}

/**
 * @brief Get the border type
 * 
 * @internal
 * 
 * @param sensor 
 * @returns 0x00: No border
 * @returns 0x01: Black Border
 * @returns 0x02: White Border 
 */
static char get_border(uint16_t sensor) {
	if (sensor < BLACK_THRESHOLD)
		return 0b01;

	if (sensor > WHITE_THRESHOLD)
		return 0b10;
	
	return 0b00;
}


/**
 * @name Get the border sensor absolute position
 * @brief 	Takes the relative position of the sensor alongside 
 * 			the absolute position of the bot from movement 
 * 			and finds the absolute position of the sensor.
 * 
 * @internal
 * 
 * @param sensor_num 0x00 (Left), 0x01 (Front-Left), 0x02 (Front-Right), 0x03 (Right)
 * @return Pos_t 
 */
static Pos_t get_border_pos(char sensor_num) {
	// Define the delta vars
	float angle_delta = 0.0;
	float radius_delta = 0.0;

	// Find the current absolute position of the CyBot. 
	Pos_t out = move_get_current_pos();

	// Switch based on which sensor we're looking for
	// Then set their respective macro to the delta vars
	switch (sensor_num) {
		case 0x00:
			angle_delta = LEFT_ANGLE;
			radius_delta = LEFT_DISTANCE;
			break;
		
		case 0x01:
			angle_delta = FRONT_LEFT_ANGLE;
			radius_delta = FRONT_LEFT_DISTANCE;
			break;
		
		case 0x02:
			angle_delta = FRONT_RIGHT_ANGLE;
			radius_delta = FRONT_RIGHT_DISTANCE;
			break;
		
		case 0x03:
			angle_delta = RIGHT_ANGLE;
			radius_delta = RIGHT_DISTANCE;
			break;
		
		default:
			// If it is an invalid sensor number then just return the current position of the cybot unmodified.
			return out;
	}

	// Find the angle in radians
	float a = (out.a + angle_delta) * (M_PI / 180.0);

	// Calculate the delta in x and y and add it to the output position
	out.x += radius_delta * cosf(a);
	out.y += radius_delta * sinf(a);

	// Return the modified output position
	return out;
}
