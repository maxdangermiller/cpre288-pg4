/**
 * @file uart.h
 * @authors Max Miller
 * @date 11/30/2026
 */

#ifndef UART_H_
#define UART_H_

#include "Timer.h"
#include <inc/tm4c123gh6pm.h>
#include "driverlib/interrupt.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "scan.h"
#include "movement.h"

// Enum to hold the command IDs
enum UART_Cmd_Values {
	UART_CMD_MV_REL = 0x01,		// Move relative
	UART_CMD_TN_REL = 0x02,		// Turn relative
	UART_CMD_MV_TO = 0x03,		// Move to position
	UART_CMD_HOME = 0x04,		// Return home
	UART_CMD_POS = 0x05,		// Get position
	UART_CMD_MAP = 0x06,		// Map
	UART_CMD_OBJS = 0x08,		// Get objects
	UART_CMD_DIST = 0x09,		// Get distance in front

	UART_CMD_OBST = 0x10,		// Obstacle Encountered
	UART_CMD_MV_UD = 0x11,		// Auto move update
	UART_CMD_SN_UP = 0x12,		// Auto scan update
	UART_CMD_BD = 0x13,			// Border Detected

	UART_CMD_DONE = 0x67  		// Reached destination
};

// Define the command type
typedef unsigned char UART_Cmd_t;


// Structure to hold a complete message. 
// The largest message has three floats, and the smallest has none. 
// The values will just be zero if they're unused by the command
typedef struct UART_Msg {
	UART_Cmd_t cmd;				// The command that was in the message

	float val1;					// The 1st value of the message
	float val2;					// The 2nd value of the message
	float val3;					// The 3rd value of the message
} UART_Msg_t;


/**
 * @brief Initialises UART functionality
 */
void uart_init(void);

/**
 * @brief Get most recent command
 * 
 * @return command_id (0 if command isn't complete)
 */
int uart_update();

/**
 * @brief Get the newest complete message
 * 
 * @return UART_Msg_t of most recent message
 */
UART_Msg_t uart_read();


/**
 * @brief Uart send basic response (code and status)
 * 
 * @param cmd code
 * @param status 0x00 for success, 0x01 for failure
 */
void uart_sendResp(char cmd, char status);

/**
 * @brief UART Send Current Position
 * 
 * @param pos to send over UART
 */
void uart_sendPos(Pos_t pos);

/**
 * @brief UART Send Distance in Front
 *
 * @param dist distance (mm) from the front of the CyBot to the first object ahead
 */
void uart_sendDist(float dist);

/**
 * @brief UART Send Scan Objects
 * 
 * @param objs to send
 * @param len of objs array
 */
void uart_sendObjs(ObjectInfo_t objs[], int len);

/**
 * @brief UART Send Obstacle
 * 
 * @param bumper that was triggered (0x01 for left, 0x02 for right, 0x03 for both)
 * @param pos of cybot where the bumper was triggered
 */
void uart_sendObst(char bumper, Pos_t pos);


/**
 * @brief Send Auto Move Update
 * 
 * @param pos 
 */
void uart_sendAutoMove(Pos_t pos);


/**
 * @brief Send Auto Scan Update
 * Very similar to uart_sendObjs except this one is sent preemptively instead of in response to a request from the conductor
 * 
 * @param objs 
 * @param len 
 */
void uart_sendAutoScan(ObjectInfo_t objs[], int len);


/**
 * @brief UART Send Border
 * 
 * @param type 0x01 for black, 0x02 for white
 * @param pos 
 */
void uart_sendBorder(char type, Pos_t pos);


/**
 * @brief UART send string
 * We can't just send the string directly anymore because 0x00 
 * doesn't mean the end of a string anymore in the uart scheme, 
 * so we have to determine length first.
 * 
 * @param data 
 */
void uart_sendStr(const char *data);


#endif /* UART_H_ */
