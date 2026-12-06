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
#include "clean_data.h"


// Global internal variables
static SensorData_t sensor_data[SCAN_STEPS];		// Stores all the sensor data in the current scan
static ObjectInfo_t objects[MAX_OBJECTS];			// Stores objects found in the last scan
static ScanMode_t scan_mode;						// Stores the current scan mode
static char str[50];								// Used to build strings to send to UART
static int cur_index = 0;							// Stores the current scanning index
static int obj_count = 0;							// Stores object count of the last scan


// Functional Prototypes
static int scan_find_objs();
static int scan_get_smallest();
static void send_o_table();
static void read_loc();
static void convert_obj(ObjectInfo_t *object);
static int identify_object(ObjectInfo_t *object, SensorDataSection_t *data_section);
static float get_linear_size(SensorDataSection_t *data_section);


/**
 * @brief Initialize IR, Ping, and servo for scanning
 */
void scan_init() {
	// All of these are required to make the scanning work
	adc_init();
    ping_init();
    servo_init();
}


/**
 * Do scan on CyBot and save the data
 * @param sensor_data
 */
void scan_start(ScanMode_t mode) {
	cur_index = 0;					// Reset the index
	scan_mode = mode;				// Set the scan mode
}

/**
 * @brief Stop scanning by setting the mode to SCAN_NONE
 */
void scan_stop() {
	scan_mode = SCAN_NONE;			// Set the scan mode to NONE (aka stop the scan)
}

/**
 * @brief Do the next scan interval
 * @pre scan_init() was called
 * @returns 1 if successful, 0 if we aren't scanning
 */
int scan_update() {
	// If we aren't scanning don't update
	if (scan_mode == SCAN_NONE) {
		return 0;
	}

	// Read at the current angle
	read_loc();
	
	// If increasing the cur_index is out of bounds, reset the index
	if (++cur_index >= SCAN_STEPS) {

		// If we are only scanning once, then stop the scan
		if (scan_mode == SCAN_ONCE) {
			scan_mode = SCAN_NONE;
		}

		
		clean_data(sensor_data, SCAN_STEPS);							// Clean full data set
		scan_find_objs();												// Identify objects from cleaned data set
		lcd_printf("FINAL PROJECT\nPG4\n\nOBJECTS: %d", obj_count);		// Show the object count on the LCD 
		uart_sendAutoScan(objects, obj_count);							// Send the objects found to The Conductor in auto mode
		
		cur_index = 0;													// Reset the scan index
	}

	// We made it through, so we successfully read the sensor interval
	return 1;
}

/**
 * @brief Blocking scan function (i.e. won't exit until full scan is complete)
 * @pre scan_init() was called
 */
void scan_block() {
	// Set the scan to do a singular scan, starting at the first index
	cur_index = 0;
	scan_mode = SCAN_ONCE;

	// Keep updating until the scan is complete
	while (scan_update());
}


/**
 * @brief Do a 360 degree scan in 5 sections
 * @note not currently used, but left here in case we might want to use it in the future
 */
void scan_around() {
	scan_block();			// Complete a full scan at 0 degrees
	move_turn_rel(72.0);	// Tell the CyBot to turn 72 degrees
	move_block();			// Keep moving until the rotation is complete

	scan_block();			// Complete a full scan at 72 degrees
	move_turn_rel(72.0);	// Tell the CyBot to turn 72 degrees
	move_block();			// Keep moving until the rotation is complete

	scan_block();			// Complete a full scan at 144 degrees
	move_turn_rel(72.0);	// Tell the CyBot to turn 72 degrees
	move_block();			// Keep moving until the rotation is complete

	scan_block();			// Complete a full scan at 216 degrees
	move_turn_rel(72.0);	// Tell the CyBot to turn 72 degrees
	move_block();			// Keep moving until the rotation is complete

	scan_block();			// Complete a full scan at 288 degrees
	move_turn_rel(72.0);	// Tell the CyBot to turn 72 degrees
	move_block();			// Keep moving until the rotation is complete

}

/**
 * @brief Do scan on CyBot for only the angle directly ahead and return the sound data
 * @param dist_ahead to do a parameterized return with
 */
void scan_ahead(double* dist_ahead) {
	servo_move((MAX_ANGLE - MIN_ANGLE) / 2);					// Move servo to 90 degrees
	float sound_d = ping_cycles_to_mm(ping_read());				// Get the ping distance
	
	// subtract distance from sensor to front of CyBot
	*dist_ahead = (float)(sound_d - CYBOT_FRONT_TO_SENSOR);		// Write to the dist_ahead pointer

}


/**
 * @brief Send data that the server expects after a complete scan
 */
void scan_uart_send() {
	clean_data(sensor_data, SCAN_STEPS);							// Clean full data set
	scan_find_objs();												// Identify objects from cleaned data set
	lcd_printf("FINAL PROJECT\nPG4\n\nOBJECTS: %d", obj_count);		// Show the object count on the LCD 
	uart_sendObjs(objects, obj_count);								// Send the objects found to The Conductor as a response (not auto mode)
}

/**
 * @brief Get the current scan mode
 * @returns the current mode 
 */
ScanMode_t scan_get_mode() {
	return scan_mode;
}


/* -------------------- Internal Methods -------------------- */

/**
 * @brief Find objects and their sizes, return the number of objects added to the array
 * 
 * @internal
 * 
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
				// Stop adding objects once the array is full
				if (obj_count < MAX_OBJECTS && identify_object(&object, &section)) {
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
 * @brief Get smallest object in scan
 * @note This is a remnant from the extended mission and is not used in our final project
 * 
 * @internal
 * 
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
 * @brief Send Object Table over UART
 * @deprecated in favor of uart_sendObjs and uart_sendAutoScan
 * 
 * @internal
 */
static void send_o_table() {
	char str[50];
	int i;
	ObjectInfo_t object;

	// sprintf(str, "\r\nObject#\tAngle (deg)\tSound Dist (mm)\tIR Dist (mm)\tWidth (mm)\tABS X\tABS Y\r\n");
	// uart_sendStr(str);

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


/**
 * @name Read Location
 * @brief Moves the servo to a location and writes the IR and Ping distances to data param
 * 
 * @internal
 */
static void read_loc() {
	// Figure out the angle that the current index represents
	float angle = cur_index * SCAN_RESOLUTION + MIN_ANGLE;

	// Move the servo to that angle
	servo_move(angle);

	// Get IR and ping distances
	double ir_distance = adc_get_dist(adc_read());
	double sound_distance = ping_cycles_to_mm(ping_read());

	// Write the ping, ir, and angles to the sensor data array at the current index
	sensor_data[cur_index].s_dist = 	(float)(sound_distance - CYBOT_FRONT_TO_SENSOR);
	sensor_data[cur_index].ir_dist = 	(float)(ir_distance - CYBOT_FRONT_TO_SENSOR);
	sensor_data[cur_index].ang = angle;
}


/**
 * @brief Convert sensor position to bot center angle and distance
 * @note does trig conversions on the object
 * 
 * @internal
 * 
 * @param object to convert
 */
static void convert_obj(ObjectInfo_t *object) {
	// Change the angle to radians and subtract 90 degrees to keep the angle in arc tangent's domain
	double as = (object->mp - 90.0) * DEG_RAD;
	double ds = object->s_dist;

	
	// double xd = ds * cos(as);				// Find the relative x position from the sensor
	// double yd = ds * sin(as);				// Find the relative y position from the sensor

	// Find the corrected angle from the center of the bot
	double ac = atan( ( ds * sin(as) ) / ( ds * cos(as) + CYBOT_S_DELTA ) ) * RAD_DEG;

	// Find the corrected distance from the center of the bot
	double dc = hypot((ds + CYBOT_S_DELTA) * cos(as), (ds + CYBOT_S_DELTA) * sin(as));

	Pos_t obj_pos;								// Define the object position struct
	Pos_t cur_pos = move_get_current_pos();		// Get the bot's absolute position
	
	// Calculate position from the center of the cybot
	obj_pos.x = cur_pos.x + dc * cos((cur_pos.a + ac) * DEG_RAD);
	obj_pos.y = cur_pos.y + dc * sin((cur_pos.a + ac) * DEG_RAD);
	obj_pos.a = 0.0;

	// Set the midpoint angle to be the the corrected angle, with the angle moved back into the 1st and 2nd quadrants
	object->mp = (float)(ac + 90.0);
	object->ir_dist = dc;
	object->pos = obj_pos;
	object->scan_pos = cur_pos;
}

/**
 * @name Identify Object
 * @brief Identify if object is in the data section
 * 
 * @internal
 * 
 * @param object is a reference to object info to write to if this is a valid object
 * @param data_section is a reference to the data section to analyze
 * 
 * @returns 1 if the section represents an object, otherwise 0.
 */
static int identify_object(ObjectInfo_t *object, SensorDataSection_t *data_section) {
	// If the section of data has a ping distance outside the maximum distance that we can trust objects at
	if (data_section->s_dist >=  MAX_OBJ_DIST) {
		return 0;
	}

	// Calculate the angular width of the data section
	const int ang_width = data_section->end_ang - data_section->start_ang;

	// Calculate the midpoint and save it to the object
	object->mp = (float)ang_width / 2.0 + data_section->start_ang;

	// save the ping and ir distances to the object
	object->s_dist = data_section->s_dist;
	object->ir_dist = data_section->ir_dist;

	// Calculate the linear size of the object
	object->len = get_linear_size(data_section);

	// recalculate midpoint, and distances using trig 
	// to find the position from the center of the bot
	convert_obj(object);

	// If the object isn't big enough or to big to be a real object, reject it.
	if (object->len < OBJECT_MIN_SIZE || object->len >= OBJECT_MAX_SIZE) {
		return 0;
	}

	// This is a real object
	return 1;
}

/**
 * @brief Get Linear Size of datasection
 * 
 * @internal
 * 
 * @param data_section SensorDataSection to find the size of it useing the angles and linear size
 * 
 * @returns linear size of the data_section
 */
static float get_linear_size(SensorDataSection_t *data_section) {
	const float a = data_section->s_dist;
	const float rad_width = (float)(data_section->end_ang - data_section->start_ang) / 360.0 * 2.0 * M_PI;

	// a^2 + b^2 - 2 * a * b * cos(ang C)
	return sqrtf((2 * a * a) - (2 * a * a * cosf(rad_width)));
}
