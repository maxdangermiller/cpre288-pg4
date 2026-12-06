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

/**
 * @brief Initialize IR, Ping, and servo for scanning
 */
void scan_init();

/**
 * Do scan on CyBot and save the data
 * @param sensor_data
 */
void scan_start(ScanMode_t mode);

/**
 * @brief Stop scanning by setting the mode to SCAN_NONE
 */
void scan_stop();

/**
 * @brief Do the next scan interval
 * @pre scan_init() was called
 * @returns 1 if successful, 0 if we aren't scanning
 */
int scan_update();

/**
 * @brief Blocking scan function (i.e. won't exit until full scan is complete)
 * @pre scan_init() was called
 */
void scan_block();

/**
 * @brief Do a 360 degree scan in 5 sections
 * @note not currently used, but left here in case we might want to use it in the future
 */
void scan_around();

/**
 * @brief Do scan on CyBot for only the angle directly ahead and return the sound data
 * @param dist_ahead to do a parameterized return with
 */
void scan_ahead(double *dist_ahead);

/**
 * @brief Send data that the server expects after a complete scan
 */
void scan_uart_send();

/**
 * @brief Get the current scan mode
 * @returns the current mode 
 */
ScanMode_t scan_get_mode();

#endif
