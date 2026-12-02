#include "clean_data.h"

static float normalize_distance(float distance, float range);
static int isolated_jump(float before, float current, float after);
static void remove_isolated_readings(SensorData_t samples[], int count);
static void flatten_sections(SensorData_t samples[], int count, int use_ir);
static void smooth_ping(SensorData_t samples[], int threshold);
static void smooth_ir(SensorData_t samples[], int threshold);


void clean_data(SensorData_t samples[], int count) {
	int i = 0;

	// Step 1: Elimantie all data over 1m
	for (i = 0; i < count; i++) {
		if (samples[i].s_dist > PING_RANGE) {
			samples[i].s_dist = PING_RANGE;
		}
		if (samples[i].ir_dist > IR_RANGE) {
			samples[i].ir_dist = IR_RANGE;
		}
	}


	// fix_outliers(sensor_data, SCAN_STEPS);

	smooth_ping(samples, JUMP_THRESHOLD);
	smooth_ir(samples, JUMP_THRESHOLD);

	// smooth(sensor_data, SCAN_STEPS, JUMP_THRESHOLD);
}

static float normalize_distance(float distance, float range)
{
    // Valid returns inside the front offset are zero mm from the CyBot
    if (!(distance >= -CYBOT_FRONT_TO_SENSOR && distance <= range)) {
        return range;
    }
    return distance < 0.0f ? 0.0f : distance;
}

static int isolated_jump(float before, float current, float after)
{
    if (fabsf(before - after) > JUMP_THRESHOLD) {
        return 0;
    }

    if (current - before > JUMP_THRESHOLD &&
        current - after > JUMP_THRESHOLD) {
        return 1;
    }
    if (before - current > JUMP_THRESHOLD &&
        after - current > JUMP_THRESHOLD) {
        return -1;
    }
    return 0;
}

static void remove_isolated_readings(SensorData_t samples[], int count)
{
    SensorData_t before = samples[0];
    int i;

    for (i = 1; i < count - 1; ++i) {
        SensorData_t current = samples[i];
        SensorData_t after = samples[i + 1];
        int ping_jump = isolated_jump(before.s_dist, current.s_dist,
                                      after.s_dist);
        int ir_jump = isolated_jump(before.ir_dist, current.ir_dist,
                                    after.ir_dist);

        // Keep a narrow dip supported by both sensors, fill isolated holes within an object even when both sensors missed the return
        if (ping_jump && (ping_jump > 0 || ir_jump != ping_jump)) {
            samples[i].s_dist = (before.s_dist + after.s_dist) * 0.5f;
        }
        if (ir_jump && (ir_jump > 0 || ping_jump != ir_jump)) {
            samples[i].ir_dist = (before.ir_dist + after.ir_dist) * 0.5f;
        }

        // Compare original readings so a repair cannot affect the next one
        before = current;
    }
}

static void flatten_sections(SensorData_t samples[], int count, int use_ir)
{
    int start = 0;

    while (start < count) {
        float mean = use_ir ? samples[start].ir_dist : samples[start].s_dist;
        int end = start + 1;
        int i;

        for (; end < count; ++end) {
            float value = use_ir ? samples[end].ir_dist : samples[end].s_dist;
            float previous = use_ir ? samples[end - 1].ir_dist
                                    : samples[end - 1].s_dist;

            // Check both the edge and the section so gradual drift cannot absorb a substantially different range
            if (fabsf(value - previous) > JUMP_THRESHOLD ||
                fabsf(value - mean) > JUMP_THRESHOLD) {
                break;
            }
            mean += (value - mean) / (float)(end - start + 1);
        }

        for (i = start; i < end; ++i) {
            if (use_ir) {
                samples[i].ir_dist = mean;
            } else {
                samples[i].s_dist = mean;
            }
        }
        start = end;
    }
}

/**
 * @brief Smooth Ping Data
 * 
 * @param sensor_data 
 * @param len 
 * @param threshold 
 */
static void smooth_ping(SensorData_t samples[], int threshold) {

	int start = DATA_START_POS;
	int i, j;

	float delta;
	float tot, avg;
	
	for (i = start + 1; i < DATA_END_POS && i < SCAN_STEPS; i++) {

		delta = fabsf(samples[i].s_dist - samples[start].s_dist);
		
		if (delta > threshold || i == DATA_END_POS - 1) {
			tot = 0.0;
			for (j = start; j < i; j++) {
				tot += samples[j].s_dist;
			}
				
			avg = tot / (float)(i - start);
				
			for (j = start; j < i; j++) {
				samples[j].s_dist = avg;
			}
			
			start = i;
		}
		i++;
	}
}

/**
 * Smooth IR
 */
static void smooth_ir(SensorData_t samples[], int threshold) {

	int start = DATA_START_POS;
	int i, j;

	float delta;
	float tot, avg;


	for (i = start + 1; i < DATA_END_POS && i < SCAN_STEPS; i++) {

		delta = fabsf(samples[i].ir_dist - samples[start].ir_dist);
		
		if ((delta > threshold && i - start > 1) || i == DATA_END_POS - 1) {
			tot = 0.0;
			for (j = start; j < i; j++) {
				tot += samples[j].ir_dist;
			}
				
			avg = tot / (float)(i - start);
				
			for (j = start; j < i; j++) {
				samples[j].ir_dist = avg;
			}
			
			start = i;
		}
		i++;
	}
	
}

