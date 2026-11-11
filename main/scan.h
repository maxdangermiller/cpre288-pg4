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
#include "uart.h"

typedef struct SensorData {
	int ang;		// Angle (degrees)
	float s_dist;	// Sound Distance (cm)
	float ir_dist;	// IR Distance (cm)
} SensorData_t;

typedef struct SensorDataSection {
	int start_ang;	// Start Angle (degrees)
	int end_ang;	// End Angle (degrees)
	float s_dist;	// Sound Distance (cm)
	float ir_dist;	// IR Distance (cm)
} SensorDataSection_t;

typedef struct ObjectInfo {
	int num;    	// Number (index)
	float mp;   	// Midpoint (degrees)
	float s_dist; 	// Sound Distance (cm)
	float ir_dist;	// IR Distance (cm)
	float len;  	// Length 
} ObjectInfo_t;

#define SCAN_RESOLUTION 2
#define MIN_ANGLE 0
#define MAX_ANGLE 180
#define SCAN_STEPS (MAX_ANGLE - MIN_ANGLE) / SCAN_RESOLUTION + 1
#define SCANS_PER_ANG 3

#define CYBOT_FRONT_TO_SENSOR 6.0

#define JUMP_THRESHOLD 25
#define OUTLIER_THRESHOLD 2
#define MAX_SECTIONS 10
#define MAX_OBJECTS 10
#define DATA_START_POS 1	// Any index of data before this point will be ignored when cleaning
#define DATA_END_POS 90		// Any index of data after this point will be ignored when cleaning

void scan_start(SensorData_t sensor_data[]);
void scan_send_table(SensorData_t sensor_data[]);
void scan_ahead(double *dist_ahead, int use_IR);

void scan_clean (SensorData_t sensor_data[], int len);
int scan_find_objs(SensorData_t sensor_data[], int len, ObjectInfo_t *objects);
int scan_get_smallest(ObjectInfo_t *objects, int len);

void scan_send_obj_table(ObjectInfo_t *objects, int object_count);

#endif
