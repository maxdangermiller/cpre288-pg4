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

typedef unsigned char UART_Cmd_t;


typedef struct UART_Msg {
	UART_Cmd_t cmd;				// The command that was in the message

	float val1;					// The 1st value of the message
	float val2;					// The 2nd value of the message
	float val3;					// The 3rd value of the message
} UART_Msg_t;


void uart_init(void);
int uart_update();
UART_Msg_t uart_read();

void uart_sendResp(char cmd, char status);
void uart_sendPos(Pos_t pos);
void uart_sendDist(float dist);
void uart_sendObjs(ObjectInfo_t objs[], int len);
void uart_sendObst(char bumper, Pos_t pos);
void uart_sendAutoMove(Pos_t pos);
void uart_sendAutoScan(ObjectInfo_t objs[], int len);
void uart_sendBorder(char type, Pos_t pos);
void uart_sendStr(const char *data);


#endif /* UART_H_ */
