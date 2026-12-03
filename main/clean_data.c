/**
 * @file clean_data.c
 * @headerfile clean_data.h
 * @authors Max Miller, Sarah Bui
 * @brief Cleans data for scan.c
 */

// Include the header
#include "clean_data.h"

// Functional prototypes
static float normalize_distance(float distance, float range);
static int isolated_jump(float before, float current, float after);
static void remove_isolated_readings(SensorData_t samples[], int count);
static void flatten_sections(SensorData_t samples[], int count, int use_ir);
static void smooth_ping(SensorData_t samples[], int threshold);
static void smooth_ir(SensorData_t samples[], int threshold);


/**
 * @brief Public method to clean a set of SensorData samples
 * 
 * @param samples samples to clean
 * @param count of samples in array to clean
 */
void clean_data(SensorData_t samples[], int count) {
	int i = 0;

	// Step 1: Eliminate all data over the max reliable range
	for (i = 0; i < count; i++) {
		// If the ping distance is greater than the PING_RANGE then set it to PING_RANGE
		if (samples[i].s_dist > PING_RANGE) {
			samples[i].s_dist = PING_RANGE;
		}
		
		// If the IR distance is greater than the IR_RANGE then set it to IR_RANGE
		if (samples[i].ir_dist > IR_RANGE) {
			samples[i].ir_dist = IR_RANGE;
		}
	}


	// Deprecated method 
	// fix_outliers(sensor_data, SCAN_STEPS);

	// Smooth the ping and ir data.
	smooth_ping(samples, JUMP_THRESHOLD);
	smooth_ir(samples, JUMP_THRESHOLD);

	// We used to do two rounds of smoothing, but it turned out to be counterproductive.
	// This is kept in case we eventually want to try again.
	// smooth(sensor_data, SCAN_STEPS, JUMP_THRESHOLD);
}


/**
 * @brief 	Normalize the distance between the smallest distance of 
 * 			CYBOT_FRONT_TO_SENSOR and the largest defined by the range parameter.
 * 
 * @internal
 * @deprecated in favor of simple mean
 * 
 * @param distance in mm to normalize
 * @param range defines the max value the distance can be
 * @return normalized distance 
 */
static float normalize_distance(float distance, float range) {
	// Valid returns inside the front offset are zero mm from the CyBot
	if (!(distance >= -CYBOT_FRONT_TO_SENSOR && distance <= range)) {
		return range;
	}
	return distance < 0.0f ? 0.0f : distance;
}

/**
 * @brief Check if a jump is isolated (i.e. an outlier).
 *
 * @internal
 * @deprecated in favor of simple mean
 *
 * @param before the current sample
 * @param current sample
 * @param after the current sample
 * @return -1:  neg. iso. spike,	1: pos. iso. spike,		0: no iso. spike
 */
static int isolated_jump(float before, float current, float after) {

	// If the before and after are not close together,
	// then this cannot be an isolated spike
	if (fabsf(before - after) > JUMP_THRESHOLD) {
		return 0;
	}

	// If the spike is positive
	if (current - before > JUMP_THRESHOLD &&
		current - after > JUMP_THRESHOLD) {
		return 1;
	}

	// If the spike is negative
	if (before - current > JUMP_THRESHOLD &&
		after - current > JUMP_THRESHOLD) {
		return -1;
	}

	// Otherwise there isn't any isolated spikes
	return 0;
}


/**
 * @brief Removed isolated readings from samples
 * 
 * @internal
 * @deprecated in favor of simple mean
 * 
 * @param samples to read
 * @param count to read
 */
static void remove_isolated_readings(SensorData_t samples[], int count) {
	// Load the first sample into the before var
	SensorData_t before = samples[0];

	SensorData_t current, after;

	// Define the loop iterator because clang is stupid
	int i;

	// Start loop at index 1 (sample #2)
	for (i = 1; i < count - 1; ++i) {
		current = samples[i];			// Store sample at index i
		after = samples[i + 1];			// Store sample at index i + 1
		
		// Get the ping jump direction (if there is one)
		int ping_jump = isolated_jump(before.s_dist, current.s_dist, after.s_dist);

		// Get the IR jump direction (if there is one)
		int ir_jump = isolated_jump(before.ir_dist, current.ir_dist, after.ir_dist);

		// Keep a narrow dip supported by both sensors, 
		// fill isolated holes within an object even when both sensors missed the return
		if (ping_jump && (ping_jump > 0 || ir_jump != ping_jump)) {
			samples[i].s_dist = (before.s_dist + after.s_dist) * 0.5f;
		}

		if (ir_jump && (ir_jump > 0 || ping_jump != ir_jump)) {
			samples[i].ir_dist = (before.ir_dist + after.ir_dist) * 0.5f;
		}

		// Move on to the next sample by setting the current data as the last data
		before = current;
	}
}


/**
 * @brief Flatten an array of sections
 * 
 * @internal
 * @deprecated in favor of simple mean
 * 
 * @param samples to flatten
 * @param count of samples
 * @param use_ir Use IR distance instead of ping distance
 */
static void flatten_sections(SensorData_t samples[], int count, int use_ir) {
	// Define variables to use in the loops
	int start = 0;
	int end;
	int i;
	float mean, value, previous;

	// Loop until the start index is at the end of what we're meant to flatten
	while (start < count) {
		// Set the inital value of mean to the first value in this loop
		mean = use_ir ? samples[start].ir_dist : samples[start].s_dist;

		// Loop through to find where end should be
		// Will stop when there's an edge
		for (end = start + 1; end < count; end++) {
			// Find the sample at the index
			value = 	use_ir ? samples[end].ir_dist 		: samples[end].s_dist;

			// Find the previous sample value
			previous = 	use_ir ? samples[end - 1].ir_dist	: samples[end - 1].s_dist;

			// Check both the edge and the section so gradual drift cannot absorb a substantially different range
			if (fabsf(value - previous) > JUMP_THRESHOLD || fabsf(value - mean) > JUMP_THRESHOLD) {
				break;
			}
			
			// Add to the mean
			mean += (value - mean) / (float)(end - start + 1);
		}

		// Write all the the samples in this section to be the mean
		for (i = start; i < end; i++) {
			if (use_ir) {
				samples[i].ir_dist = mean;
			} else {
				samples[i].s_dist = mean;
			}
		}

		// Now next loop start where we ended this section
		start = end;
	}
}

/**
 * @brief Smooth Ping Data
 * @implements simple average technique, as opposed to the flatten_sections/remove_isolated_readings technique
 * 
 * @internal
 * 
 * @param sensor_data samples to smooth
 * @param len is length of samples to smooth
 * @param threshold of a jump to smooth
 */
static void smooth_ping(SensorData_t samples[], int threshold) {

	// Define all variable to use throughout the program.
	// Define them here to prevent unnecessary memory useage.
	int start = DATA_START_POS;
	int i, j;

	float delta;
	float tot, avg;
	
	// Starting at the second sample, loop through each of the scan steps until we reach the end
	for (i = start + 1; i < DATA_END_POS && i < SCAN_STEPS; i++) {

		// Calculate the difference between the current sample and the previous sample
		delta = fabsf(samples[i].s_dist - samples[start].s_dist);
		
		// If the delta is greater than the threshold or we're at the end, 
		// set everything from the start to the current position to the average of the section.
		if (delta > threshold || i == DATA_END_POS - 1) {
			// Set the total to zero.
			tot = 0.0;

			// Add up all the values to total
			for (j = start; j < i; j++) {
				tot += samples[j].s_dist;
			}
			
			// Find the average (mean) of the values
			avg = tot / (float)(i - start);
			
			// Write each of the ping values to be the average
			for (j = start; j < i; j++) {
				samples[j].s_dist = avg;
			}
			
			// Start sample is now where we left off
			start = i;
		}
	}
}

/**
 * @brief Smooth IR Data
 * @implements simple average technique, as opposed to the flatten_sections/remove_isolated_readings technique
 * 
 * @internal
 * 
 * @param sensor_data samples to smooth
 * @param len is length of samples to smooth
 * @param threshold of a jump to smooth
 */
static void smooth_ir(SensorData_t samples[], int threshold) {

	// Define all variable to use throughout the program.
	// Define them here to prevent unnecessary memory useage.
	int start = DATA_START_POS;
	int i, j;

	float delta;
	float tot, avg;


	// Starting at the second sample, loop through each of the scan steps until we reach the end
	for (i = start + 1; i < DATA_END_POS && i < SCAN_STEPS; i++) {

		// Calculate the difference between the current sample and the previous sample
		delta = fabsf(samples[i].ir_dist - samples[start].ir_dist);
		
		// If the delta is greater than the threshold or we're at the end, 
		// set everything from the start to the current position to the average of the section.
		if ((delta > threshold && i - start > 1) || i == DATA_END_POS - 1) {
			// Set the total to zero.
			tot = 0.0;

			// Add up all the values to total
			for (j = start; j < i; j++) {
				tot += samples[j].ir_dist;
			}
			
			// Find the average (mean) of the values
			avg = tot / (float)(i - start);
			
			// Write each of the IR values to be the average
			for (j = start; j < i; j++) {
				samples[j].ir_dist = avg;
			}
			
			// Start sample is now where we left off
			start = i;
		}
	}
	
}

