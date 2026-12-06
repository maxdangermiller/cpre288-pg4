/**
 * @name Scan
 * @file scan.c
 * @author Max Miller
 */
#ifndef SCAN_H

#define SCAN_H

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "movement.h"

#define SCAN_RESOLUTION 2
#define MIN_ANGLE 0
#define MAX_ANGLE 180
#define SCAN_STEPS (MAX_ANGLE - MIN_ANGLE) / SCAN_RESOLUTION + 1
#define SCANS_PER_ANG 3

#define CYBOT_FRONT_TO_SENSOR 60.0

#define JUMP_THRESHOLD 100
#define OUTLIER_THRESHOLD 2
#define MAX_SECTIONS 10
#define MAX_OBJECTS 10
#define DATA_START_POS 1	// Any index of data before this point will be ignored when cleaning
#define DATA_END_POS 90		// Any index of data after this point will be ignored when cleaning

// Distances and sizes are in mm
#define PING_RANGE 1250.0
#define IR_RANGE 2000.0
#define MAX_OBJ_DIST 1000.0
#define OBJECT_MIN_SIZE 25.0
#define OBJECT_MAX_SIZE 300.0
#define CYBOT_S_DELTA 100.0	// Cybot to sensor distance

#define DEG_RAD M_PI / 180.0		// Degrees to radians
#define RAD_DEG 180.0 / M_PI		// Radians to degrees

typedef struct SensorData {
	int ang;		// Angle (degrees)
	float s_dist;	// Sound Distance (mm)
	float ir_dist;	// IR Distance (mm)
} SensorData_t;

typedef struct SensorDataSection {
	int start_ang;	// Start Angle (degrees)
	int end_ang;	// End Angle (degrees)
	float s_dist;	// Sound Distance (mm)
	float ir_dist;	// IR Distance (mm)
} SensorDataSection_t;

typedef struct ObjectInfo {
	int num;    	// Number (index)
	float mp;   	// Midpoint (degrees)
	float s_dist; 	// Sound Distance (mm)
	float ir_dist;	// IR Distance (mm)
	float len;  	// Length (mm)
	Pos_t pos;		// Store absolute position
	Pos_t scan_pos;	// Store absolute position where the CyBot was when it was detected
} ObjectInfo_t;

typedef enum ScanMode {
	SCAN_NONE,					// Not scaning
	SCAN_ONCE,					// Scan once then go back to none
	SCAN_CONT					// Scan continuously
} ScanMode_t;

void scan_init();

void scan_start(ScanMode_t mode);
void scan_stop();

int scan_update();

void scan_block();
void scan_around();

void scan_ahead(double *dist_ahead);

void scan_uart_send();

ScanMode_t scan_get_mode();

#endif
