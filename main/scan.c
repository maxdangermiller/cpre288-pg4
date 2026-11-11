/**
 * @name Scan
 * @headerfile scan.h
 * @author Max Miller
 */
#include "scan.h"
#include "uart.h"
#include "adc.h"
#include "ping.h"
#include "servo.h"


static int outlier_ratio(float one, float two);
static void fix_outliers(SensorData_t sensor_data[], int len);
static void smooth_ping(SensorData_t sensor_data[], int len, int threshold);
static void smooth_ir(SensorData_t sensor_data[], int len, int threshold);
static double convert_s_ang(double a_s, double d_s);
static int identify_object(ObjectInfo_t *object, SensorDataSection_t *data_section);
static float get_linear_size(SensorDataSection_t *data_section);

/**
 * Do scan on CyBot and save the data
 * @param sensor_data
 */
void scan_start(SensorData_t sensor_data[]) {
	int i;

	float sound_distance, ir_distance;

	float degrees = 0.0;

	for (i = 0; i < SCAN_STEPS; i++) {
		degrees = i * SCAN_RESOLUTION + MIN_ANGLE;

		servo_move(degrees);

		ir_distance = adc_get_dist(adc_read());
		sound_distance = ping_cycles_to_cm(ping_read());
	
		sensor_data[i].s_dist = (float)(sound_distance - CYBOT_FRONT_TO_SENSOR);
		sensor_data[i].ir_dist = (float)(ir_distance - CYBOT_FRONT_TO_SENSOR);
	
        sensor_data[i].ang = degrees;
	}
}


/**
 * Do scan on CyBot for only the angle directly ahead and return the sound data
 * @param sensor_data
 */
void scan_ahead(double *dist_ahead, int use_IR) {

	servo_move((MAX_ANGLE - MIN_ANGLE) / 2);

	float sound_d = ping_cycles_to_cm(ping_read());
	
	// subtract distance from sensor to front of CyBot
	*dist_ahead = (float)(sound_d - CYBOT_FRONT_TO_SENSOR);

}

/**
 * Send scan back to the uart connection
 * @param sensor_data
 */
void scan_send_table(SensorData_t sensor_data[]) {
	
	int i;
	char str[50];

	sprintf(str, "Angle(Degrees)\tSound Distance(cm)\tIR Distance (cm)\r\n");

	uart_sendStr(str);

	for(i = 0; i < SCAN_STEPS; i++) {
		// Print Data Line
		sprintf(str, "%d\t\t%f\t\t%f\r\n", sensor_data[i].ang, sensor_data[i].s_dist, sensor_data[i].ir_dist);

		uart_sendStr(str);
	}
}


/**
 * Clean Data
 * @brief Cleans sensor data array by using edge-averages
 * @param sensor_data array of SensorData
 * @param len length of sensor_data array
 */
void scan_clean(SensorData_t sensor_data[], int len) {

	int i = 0;

	// Step 1: Elimantie all data over 1m
	for (i = 0; i < len; i++) {
		if (sensor_data[i].s_dist > 125.0) {
			sensor_data[i].s_dist = 125.0;
		}
		if (sensor_data[i].ir_dist > 200.0) {
			sensor_data[i].ir_dist = 200.0;
		}
	}


	// fix_outliers(sensor_data, len);

	smooth_ping(sensor_data, len, 10);
	smooth_ir(sensor_data, len, 10);

	// smooth(sensor_data, len, 10);
}

/**
 * Find objects and their sizes, return the number of objects added to the array
 * @param sensor_data data
 * @param len length of sensor data
 * @param objects array of objects
 * @returns objects found count
 */
int scan_find_objs(SensorData_t sensor_data[], int len, ObjectInfo_t* objects) {
	// Find edges

	int i;

	ObjectInfo_t object;
	SensorDataSection_t section;

	int obj_index = 0;
	
	int start = DATA_START_POS;

	for (i = DATA_START_POS + 1; i < DATA_END_POS; i++) {
		if (sensor_data[i].ir_dist != sensor_data[i-1].ir_dist) {
			section.start_ang = sensor_data[start].ang;
			section.end_ang = sensor_data[i - 1].ang;
			section.s_dist = sensor_data[start].s_dist;
			section.ir_dist = sensor_data[start].ir_dist;

			if (
				sensor_data[start - 1].ir_dist > section.ir_dist && 
				sensor_data[i].ir_dist > section.ir_dist &&
				section.s_dist < 100.0
			) {
				if (identify_object(&object, &section)) {
					object.num = obj_index + 1;
					objects[obj_index++] = object;
				}
			}

			start = i;
		}
	}


	section.start_ang = sensor_data[start].ang;
	section.end_ang = sensor_data[len - 1].ang;
	section.s_dist = sensor_data[start].s_dist;
	section.ir_dist = sensor_data[start].ir_dist;

	// Don't count the last section as an object
	/*
	if (identify_object(&object, &section)) {
		object.num = obj_index + 1;
		objects[obj_index++] = object;
	}
	*/

	return obj_index;
}

/**
 * @param objects
 * @param len length
 * @returns index in objects of smallest object
 */
int scan_get_smallest(ObjectInfo_t *objects, int len) {
	int min = 0;
	int i;

	for (i = 1; i < len; i++) {
		if (objects[i].len < objects[min].len) {
			min = i;
		}
	}

	return min;
}

/**
 * Send Object Table
 * @param objects
 * @param object_count
 */
void scan_send_obj_table(ObjectInfo_t *objects, int object_count) {
	char str[50];
	int i;
	ObjectInfo_t object;

	sprintf(str, "\r\nObject#\tAngle (deg)\tSound Dist (cm)\tIR Dist (cm)\tWidth (cm)\r\n");
	uart_sendStr(str);

	for(i = 0; i < object_count; i++) {
		object = objects[i];
		sprintf(str, "%d\t\t%.1f\t\t%.2f\t\t%.2f\t\t%.2f\r\n", object.num, object.mp, object.s_dist, object.ir_dist, object.len);
		uart_sendStr(str);
	}
}

/* -------------------- Internal Methods -------------------- */

/**
 * Find the ratio of the outliers
 * @param one first number
 * @param two second number
 */
static int outlier_ratio(float one, float two) {
	if (one > 40.0 && two > 40.0) {
		return 1;
	}

	float val = fabsf(one / two);

	return 0.67 < val && val < 1.5;
}

/**
 * Fix Outliers
 * @param sensor_data
 * @param len
 * @deprecated
 */
static void fix_outliers(SensorData_t sensor_data[], int len) {
	int i;
	SensorData_t pre, cur, nxt;
	float pre_dt_s, pre_dt_ir, nxt_dt_s, nxt_dt_ir;

	float avg_s, avg_ir;

	for (i = 1; i < len - 1; i++) {

		pre = sensor_data[i - 1];
		cur = sensor_data[i];
		nxt = sensor_data[i + 1];
		
		// pre_dt_s = cur.s_dist - pre.s_dist;
		pre_dt_ir = cur.ir_dist - pre.ir_dist;

		// nxt_dt_s = cur.s_dist - nxt.s_dist;
		nxt_dt_ir = cur.ir_dist - nxt.ir_dist;
		
		// avg_s = (pre.s_dist + nxt.s_dist) / 2.0;
		avg_ir = (pre.ir_dist + nxt.ir_dist) / 2.0;

		/*
		if (outlier_ratio(pre_dt_s, nxt_dt_s)) {
			if (pre_dt_s > OUTLIER_THRESHOLD && nxt_dt_s > OUTLIER_THRESHOLD) {
				sensor_data[i].s_dist = avg_s;
			}
			else if (pre_dt_s < -OUTLIER_THRESHOLD && nxt_dt_s < -OUTLIER_THRESHOLD) {
				sensor_data[i].s_dist = avg_s;
			}
		}
		*/
		
		if (outlier_ratio(pre_dt_ir, nxt_dt_ir)) {

			if (pre_dt_ir > OUTLIER_THRESHOLD && nxt_dt_ir > OUTLIER_THRESHOLD) {
				sensor_data[i].ir_dist = avg_ir;
			}
			
	
			if (pre_dt_ir < -OUTLIER_THRESHOLD && nxt_dt_ir < -OUTLIER_THRESHOLD) {
				sensor_data[i].ir_dist = avg_ir;
			}
		}

	}
}

/**
 * @brief Smooth Ping Data
 * 
 * @param sensor_data 
 * @param len 
 * @param threshold 
 */
static void smooth_ping(SensorData_t sensor_data[], int len, int threshold) {

	int start = DATA_START_POS;
	int i, j;

	float delta;
	float tot, avg;
	
	for (i = start + 1; i < DATA_END_POS && i < len; i++) {

		delta = fabsf(sensor_data[i].s_dist - sensor_data[start].s_dist);
		// delta_ir = fabsf(sensor_data[i].ir_dist - sensor_data[start].ir_dist);
		
		if (delta > threshold || i == DATA_END_POS - 1) {
			tot = 0.0;
			for (j = start; j < i; j++) {
				tot += sensor_data[j].s_dist;
			}
				
			avg = tot / (float)(i - start);
				
			for (j = start; j < i; j++) {
				sensor_data[j].s_dist = avg;
			}
			
			start = i;
		}
		i++;
	}
}

/**
 * Smooth IR
 */
static void smooth_ir(SensorData_t sensor_data[], int len, int threshold) {

	int start = DATA_START_POS;
	int i, j;

	float delta;
	float tot, avg;


	for (i = start + 1; i < DATA_END_POS && i < len; i++) {

		delta = fabsf(sensor_data[i].ir_dist - sensor_data[start].ir_dist);
		
		if ((delta > threshold && i - start > 1) || i == DATA_END_POS - 1) {
			tot = 0.0;
			for (j = start; j < i; j++) {
				tot += sensor_data[j].ir_dist;
			}
				
			avg = tot / (float)(i - start);
				
			for (j = start; j < i; j++) {
				sensor_data[j].ir_dist = avg;
			}
			
			start = i;
		}
		i++;
	}

	/*
	start = DATA_START_POS;
	
	int had_last_delta = 0;
	float last_delta = 0;
	
	float min;
	int min_start, min_end;
	
	// This time make sure each section is not going the same direction
	for (i = start; i < DATA_END_POS && i < len; i++) {
		
		delta = sensor_data[i].ir_dist - sensor_data[i - 1].ir_dist;
		
		if (fabs(delta) < 0.5) {
			// do nothing
		}
		
		else if (!had_last_delta) {
			had_last_delta = 1;
			last_delta = delta;
			start = i;
		}
		
		else if ((delta * last_delta) < 0) {
			min = 200.0;
			min_start = -1;
			min_end = -1;
			
			for (j = start; j < i; j++) {
				if (sensor_data[j].ir_dist < min) {
					min_start = j;
					min = sensor_data[j].ir_dist;
				}
				else if (fabs(sensor_data[j].ir_dist - min) < 0.1) {
					min_end = j;
				}
			}
			
			for (j = start; j < i; j++) {
				sensor_data[j].ir_dist = min;
			}
			start = i;
			last_delta = delta;
		}
	}
	*/
	
}

/**
 * Convert Sensor Angle to Bot Angle
 * @param a_s angle in degrees
 * @param d_s distance in cm
 */
static double convert_s_ang(double a_s, double d_s) {
	a_s = (a_s - 90.0) * (M_PI / 180.0);
	d_s = d_s + 6.0;
	// np.atan((clean_s_dists * np.sin(new_rads)) / (clean_s_dists * np.cos(new_rads) + 10.0)) + (np.pi / 2.0)
	double corrected = atan((d_s * sin(a_s)) / (d_s * cos(a_s) + 10.0)) + (M_PI / 2.0);
	return corrected * 180.0 / M_PI;

}

/**
 * Identify Object
 * @brief Identify if object is in the data section
 * @param object is a reference to object info to write to if this is a valid object
 * @param data_section is a reference to the data section to analyze
 */
static int identify_object(ObjectInfo_t *object, SensorDataSection_t *data_section) {
	if (data_section->s_dist >=  100) {
		return 0;
	}

	const int ang_width = data_section->end_ang - data_section->start_ang;

	object->mp = (float)ang_width / 2.0 + data_section->start_ang;

	//recalculate midpoint using trig 
	object->mp = convert_s_ang(object->mp, data_section->s_dist);
	
	object->s_dist = data_section->s_dist;
	object->ir_dist = data_section->ir_dist;
	object->len = get_linear_size(data_section);

	if (object->len < 2.5 || object->len >= 30.0) {
		return 0;
	}

	return 1;
}

/**
 * Get Linear Size
 * @param data_section SensorDataSection to find the size of it useing the angles and linear size
 */
static float get_linear_size(SensorDataSection_t *data_section) {
	const float a = data_section->s_dist;
	const float rad_width = (float)(data_section->end_ang - data_section->start_ang) / 360.0 * 2.0 * M_PI;

	// a^2 + b^2 - 2 * a * b * cos(ang C)
	return sqrtf((2 * a * a) - (2 * a * a * cosf(rad_width)));
}
