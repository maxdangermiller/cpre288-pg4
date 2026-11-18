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
#include "movement.h"


static SensorData_t sensor_data[SCAN_STEPS];
static ObjectInfo_t objects[MAX_OBJECTS];
static ScanMode_t scan_mode;
static char str[50];
static int cur_index = 0;
static int obj_count = 0;


static void send_d_table();

static void scan_clean();
static int scan_find_objs();
static int scan_get_smallest();

static void send_o_table();

static void read_loc();
static int outlier_ratio(float one, float two);
static void fix_outliers();
static void smooth_ping(int threshold);
static void smooth_ir(int threshold);
static double convert_s_ang(double a_s, double d_s);
static void convert_obj(ObjectInfo_t *object);
static int identify_object(ObjectInfo_t *object, SensorDataSection_t *data_section);
static float get_linear_size(SensorDataSection_t *data_section);


/**
 * @brief Initize IR, Ping, and servo for scanning
 */
void scan_init() {
	adc_init();
    ping_init();
    servo_init();
}


/**
 * Do scan on CyBot and save the data
 * @param sensor_data
 */
void scan_start(ScanMode_t mode) {
	cur_index = 0;
	scan_mode = mode;
}

/**
 * @brief Do the next scan interval
 * @returns 1 if successful
 */
int scan_update() {
	// If we aren't scanning don't update
	if (scan_mode == SCAN_NONE) {
		return 0;
	}

	read_loc();
	
	// If increasing the cur_index is out of bounds, reset the index
	if (++cur_index >= SCAN_STEPS) {

		// If we are only scanning once, then stop the scan
		if (scan_mode == SCAN_ONCE) {
			scan_mode = SCAN_NONE;
		}
		cur_index = 0;

		scan_uart_send();
	}

	// We made it through, so we successfully read the sensor interval
	return 1;
}

/**
 * Blocking scan function (i.e. won't exit until full scan is complete)
 */
void scan_block() {
	cur_index = 0;
	scan_mode = SCAN_ONCE;

	while (scan_update());
}

void scan_arround() {
	scan_block();
	move_turn_rel(72.0);
	move_block();
	
	scan_block();
	move_turn_rel(72.0);
	move_block();

	scan_block();
	move_turn_rel(72.0);
	move_block();

	scan_block();
	move_turn_rel(72.0);
	move_block();

	scan_block();
	move_turn_rel(72.0);
	move_block();

	scan_block();
	move_turn_rel(72.0);
	move_block();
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
 * @brief Send data that the server expects after a complete scan
 */
void scan_uart_send() {
	uart_sendStr("**Raw noisy sensor data**\r\n");
    send_d_table();

	scan_clean();
}


/**
 * @brief Send data that the server expects after a complete scan
 */
void scan_uart_send() {
	uart_sendStr("**Raw noisy sensor data**\r\n");
    send_d_table();

	scan_clean();
    
    // Send Cleaned Sensor Data
    uart_sendStr("** Cleaned data **\r\n");
    send_d_table();
    
    // Determine Object count
    scan_find_objs();
    
    // Send the object table to PuTTy
    send_o_table();
    
    int smallest_index = scan_get_smallest();
    sprintf(str, "Smallest Object is #%d\r\n", objects[smallest_index].num);
    uart_sendStr(str);
}


/**
 * Clean Data
 * @brief Cleans sensor data array by using edge-averages
 * @param sensor_data array of SensorData
 * @param len length of sensor_data array
 */
static void scan_clean() {

	int i = 0;

	// Step 1: Elimantie all data over 1m
	for (i = 0; i < SCAN_STEPS; i++) {
		if (sensor_data[i].s_dist > PING_RANGE) {
			sensor_data[i].s_dist = PING_RANGE;
		}
		if (sensor_data[i].ir_dist > IR_RANGE) {
			sensor_data[i].ir_dist = IR_RANGE;
		}
	}


	// fix_outliers(sensor_data, SCAN_STEPS);

	smooth_ping(JUMP_THRESHOLD);
	smooth_ir(JUMP_THRESHOLD);

	// smooth(sensor_data, SCAN_STEPS, JUMP_THRESHOLD);
}


/**
 * Find objects and their sizes, return the number of objects added to the array
 * @param sensor_data data
 * @param len length of sensor data
 * @param objects array of objects
 * @returns objects found count
 */
static int scan_find_objs() {
	// Find edges

	int i;

	ObjectInfo_t object;
	SensorDataSection_t section;

	obj_count = 0;
	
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
				section.s_dist <= MAX_OBJ_DIST
			) {
				if (identify_object(&object, &section)) {
					object.num = obj_count + 1;
					objects[obj_count++] = object;
				}
			}

			start = i;
		}
	}


	section.start_ang = sensor_data[start].ang;
	section.end_ang = sensor_data[SCAN_STEPS - 1].ang;
	section.s_dist = sensor_data[start].s_dist;
	section.ir_dist = sensor_data[start].ir_dist;

	return obj_count;
}


/**
 * @param objects
 * @param len length
 * @returns index in objects of smallest object
 */
static int scan_get_smallest() {
	int min = 0;
	int i;

	for (i = 1; i < SCAN_STEPS; i++) {
		if (objects[i].len < objects[min].len) {
			min = i;
		}
	}

	return min;
}


/**
 * Send scan back to the uart connection
 * @param sensor_data
 */
static void send_d_table() {
	int i;

	sprintf(str, "Angle(Degrees)\tSound Distance(cm)\tIR Distance (cm)\r\n");

	uart_sendStr(str);

	for(i = 0; i < SCAN_STEPS; i++) {
		// Print Data Line
		sprintf(str, "%d\t\t%f\t\t%f\r\n", sensor_data[i].ang, sensor_data[i].s_dist, sensor_data[i].ir_dist);

		uart_sendStr(str);
	}
}


/**
 * Send Object Table
 * @param objects
 * @param object_count
 */
static void send_o_table() {
	char str[50];
	int i;
	ObjectInfo_t object;

	sprintf(str, "\r\nObject#\tAngle (deg)\tSound Dist (cm)\tIR Dist (cm)\tWidth (cm)\tABS X\tABS Y\r\n");
	uart_sendStr(str);

	for(i = 0; i < obj_count; i++) {
		object = objects[i];
		sprintf(
			str, 
			"%d\t%.1f\t\t%.2f\t\t%.2f\t\t%.2f\t\t%.2f\t%.2f\r\n", 
			object.num, object.mp, 
			object.s_dist, object.ir_dist, 
			object.len, 
			object.pos.x, object.pos.y
		);
		uart_sendStr(str);
	}
}

/* -------------------- Internal Methods -------------------- */

/**
 * Read Location
 * @brief Moves the servo to a location and writes the IR and Ping distnaces to data param
 */
static void read_loc() {
	float angle = cur_index * SCAN_RESOLUTION + MIN_ANGLE;
	servo_move(angle);

	double ir_distance = adc_get_dist(adc_read());
	double sound_distance = ping_cycles_to_cm(ping_read());

	sensor_data[cur_index].s_dist = 	(float)(sound_distance - CYBOT_FRONT_TO_SENSOR);
	sensor_data[cur_index].ir_dist = 	(float)(ir_distance - CYBOT_FRONT_TO_SENSOR);
	sensor_data[cur_index].ang = angle;
}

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
static void fix_outliers() {
	int i;
	SensorData_t pre, cur, nxt;
	float pre_dt_s, pre_dt_ir, nxt_dt_s, nxt_dt_ir;

	float avg_s, avg_ir;

	for (i = 1; i < SCAN_STEPS - 1; i++) {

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
static void smooth_ping(int threshold) {

	int start = DATA_START_POS;
	int i, j;

	float delta;
	float tot, avg;
	
	for (i = start + 1; i < DATA_END_POS && i < SCAN_STEPS; i++) {

		delta = fabsf(sensor_data[i].s_dist - sensor_data[start].s_dist);
		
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
static void smooth_ir(int threshold) {

	int start = DATA_START_POS;
	int i, j;

	float delta;
	float tot, avg;


	for (i = start + 1; i < DATA_END_POS && i < SCAN_STEPS; i++) {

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
	
}

/**
 * Convert Sensor Angle to Bot Angle
 * @param a_s angle in degrees
 * @param d_s distance in cm
 * @deprecated
 */
static double convert_s_ang(double a_s, double d_s) {
	a_s = (a_s - 90.0) * DEG_RAD;
	d_s = d_s + 6.0;
	// np.atan((clean_s_dists * np.sin(new_rads)) / (clean_s_dists * np.cos(new_rads) + 10.0)) + (np.pi / 2.0)
	double corrected = atan((d_s * sin(a_s)) / (d_s * cos(a_s) + 10.0)) + M_PI_2;
	return corrected * RAD_DEG;

}


/**
 * Convert sensor position to bot center angle and distance
 * @brief does trig conversions on the object
 * @param object to convert
 */
static void convert_obj(ObjectInfo_t *object) {
	// Change the angle to radians and subtract 90 degrees to keep the angle in arc tangent's domain
	double as = (object->mp - 90.0) * DEG_RAD;
	double ds = object->s_dist;

	
	// double xd = ds * cos(as);				// Find the relitive x position from the sensor
	// double yd = ds * sin(as);				// Find the relitive y position from the sensor

	// Find the corrected angle from the center of the bot
	double ac = atan( ( ds * sin(as) ) / ( ds * cos(as) + CYBOT_S_DELTA ) ) * RAD_DEG;

	double dc = hypot((ds + CYBOT_S_DELTA) * cos(as), (ds + CYBOT_S_DELTA) * sin(as));

	// Calculate position from the center of the cybot
	Pos_t obj_pos;
	Pos_t cur_pos = move_get_current_pos();

	// 1 116.9  27.54  39.06  5.58  12.45 -24.57
	// 0 + 27.54 * cos(0 + )
	
	obj_pos.x = cur_pos.x + 10.0 * dc * cos((cur_pos.a + ac) * DEG_RAD);
	obj_pos.y = cur_pos.y + 10.0 * dc * sin((cur_pos.a + ac) * DEG_RAD);
	obj_pos.a = 0.0;

	// Set the midpoint angle to be the the corrected angle, with the angle moved back into the 1st and 2nd quadrents
	object->mp = (float)(ac + 90.0);
	object->ir_dist = dc;
	object->pos = obj_pos;
	object->scan_pos = cur_pos;
}

/**
 * Identify Object
 * @brief Identify if object is in the data section
 * @param object is a reference to object info to write to if this is a valid object
 * @param data_section is a reference to the data section to analyze
 */
static int identify_object(ObjectInfo_t *object, SensorDataSection_t *data_section) {
	if (data_section->s_dist >=  MAX_OBJ_DIST) {
		return 0;
	}

	const int ang_width = data_section->end_ang - data_section->start_ang;

	object->mp = (float)ang_width / 2.0 + data_section->start_ang;

	
	object->s_dist = data_section->s_dist;
	object->ir_dist = data_section->ir_dist;
	object->len = get_linear_size(data_section);

	//recalculate midpoint using trig 
	convert_obj(object);

	if (object->len < OBJECT_MIN_SIZE || object->len >= OBJECT_MAX_SIZE) {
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
