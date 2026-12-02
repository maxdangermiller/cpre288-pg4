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
#define LEFT_ANGLE 80.0 // 10 degrees
#define FRONT_LEFT_ANGLE 10.0 // 80 degrees 
#define FRONT_RIGHT_ANGLE -10.0 // 100 degrees
#define RIGHT_ANGLE -80.0 //170 degrees

#define CLIFF_LEFT_BM			0b11000000
#define CLIFF_LEFT_SHIFT		0x6
#define CLIFF_FRONT_LEFT_BM		0b00110000
#define CLIFF_FRONT_LEFT_SHIFT	0x4
#define CLIFF_FRONT_RIGHT_BM	0b00001100
#define CLIFF_FRONT_RIGHT_SHIFT	0x2
#define CLIFF_RIGHT_BM			0b00000011
#define CLIFF_RIGHT_SHIFT		0x0

//array to format boundary info
char str[100];

static oi_t* cyBot;

// Functional Prototypes
static char get_border(uint16_t sensor);
static Pos_t get_border_pos(char sensor_num);

void cliff_print_lcd(const oi_t *cyBot)
{
	// Check for black tape (hole)
	if (cyBot->cliffLeftSignal < BLACK_THRESHOLD ||
		cyBot->cliffFrontLeftSignal < BLACK_THRESHOLD ||
		cyBot->cliffFrontRightSignal < BLACK_THRESHOLD ||
		cyBot->cliffRightSignal < BLACK_THRESHOLD)
	{
	
		lcd_printf("HOLE DETECTED!\nBlack tape");
	}
	
	// Check for white tape (boundary)
	else if (cyBot->cliffLeftSignal > WHITE_THRESHOLD ||
			cyBot->cliffFrontLeftSignal > WHITE_THRESHOLD ||
			cyBot->cliffFrontRightSignal > WHITE_THRESHOLD ||
			cyBot->cliffRightSignal > WHITE_THRESHOLD)
	{
	
		lcd_printf("BOUNDARY!\nWhite tape");
	}
	
	// No tape detected
	else
	{
		lcd_printf("No tape detected");
	}
}

void cliff_init(oi_t *cyBotPtr) {
	cyBot = cyBotPtr;
}

void cliff_update()  {
	/*
		Create a function that detects if the cybot is on a boundary
		pull data from the cliff boundaries 
		while the boundaries are triggered the function needs to collect the following data: 
			integer 1 if white 
			integer 2 if black
			x and y coordinates in relation to the cybot's staring location as the origin
	*/ 

	char state = 0b00000000;

	state += get_border(cyBot->cliffLeftSignal) 		<< CLIFF_LEFT_SHIFT;
	state += get_border(cyBot->cliffFrontLeftSignal) 	<< CLIFF_FRONT_LEFT_SHIFT;
	state += get_border(cyBot->cliffFrontRightSignal) 	<< CLIFF_FRONT_RIGHT_SHIFT;
	state += get_border(cyBot->cliffRightSignal) 		<< CLIFF_FRONT_RIGHT_BM;

	if (!state) 
		return;

	move_abort();
	// move_backward(20);
	
	// If the cliff is on the left sensor
	if (state & CLIFF_LEFT_BM) {
		uart_sendBorder((state & CLIFF_LEFT_BM) >> CLIFF_LEFT_SHIFT, get_border_pos(0x00));
		move_turn_rel(LEFT_ANGLE + 180);
	}
	// If the cliff is on the front left sensor
	else if (state & CLIFF_FRONT_LEFT_BM) {
		uart_sendBorder((state & CLIFF_FRONT_LEFT_BM) >> CLIFF_FRONT_LEFT_SHIFT, get_border_pos(0x01));
		move_turn_rel(FRONT_LEFT_ANGLE + 180);
	}
	// If the cliff is on the front right sensor
	else if (state & CLIFF_FRONT_RIGHT_BM) {
		uart_sendBorder((state & CLIFF_FRONT_RIGHT_BM) >> CLIFF_FRONT_RIGHT_SHIFT, get_border_pos(0x02));
		move_turn_rel(FRONT_RIGHT_ANGLE + 180);
	}
	// If the cliff is on the right sensor
	else if (state & CLIFF_RIGHT_BM) {
		uart_sendBorder((state & CLIFF_RIGHT_BM) >> CLIFF_RIGHT_SHIFT, get_border_pos(0x03));
		move_turn_rel(RIGHT_ANGLE + 180);
	}

	move_block();
	move_forward(50);
}

/**
 * @brief Get the border type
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
 * @brief Get the border pos object
 * 
 * @param sensor_num 0x00 (Left), 0x01 (Front-Left), 0x02 (Front-Right), 0x03 (Right)
 * @return Pos_t 
 */
static Pos_t get_border_pos(char sensor_num) {
	float angle_delta = 0.0;
	float radius_delta = 0.0;

	Pos_t out = move_get_current_pos();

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
			return out;
	}

	float a = (out.a + angle_delta) * (M_PI / 180.0);
	out.x += radius_delta * cosf(a);
	out.y += radius_delta * sinf(a);

	return out;
}
