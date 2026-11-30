#include "clean_data.h"

static float normalize_distance(float distance, float range)
{
    // Valid returns inside the front offset are zero cm from the CyBot
    if (!(distance >= -CYBOT_FRONT_TO_SENSOR && distance <= range)) {
        return range;
    }
    return distance < 0.0f ? 0.0f : distance;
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

static void filter_ir(SensorData_t samples[], int count)
{
    float before;
    int i;

    // Repair isolated IR spikes using the original neighbors.
    before = samples[0].ir_dist;
    for (i = 1; i < count - 1; ++i) {
        float current = samples[i].ir_dist;
        float after = samples[i + 1].ir_dist;

        if (before > -CYBOT_FRONT_TO_SENSOR &&
            current > -CYBOT_FRONT_TO_SENSOR && after > -CYBOT_FRONT_TO_SENSOR &&
            fabsf(before - after) < 5.0f &&
            fabsf(current - before) >= 5.0f &&
            fabsf(current - after) >= 5.0f) {
            samples[i].ir_dist = (before + after) / 2.0f;
        }
        before = current;
    }

    // Smooth gentle variations using the despiked neighbors.
    before = samples[0].ir_dist;
    for (i = 1; i < count - 1; ++i) {
        float current = samples[i].ir_dist;
        float after = samples[i + 1].ir_dist;

        if (before > -CYBOT_FRONT_TO_SENSOR &&
            current > -CYBOT_FRONT_TO_SENSOR && after > -CYBOT_FRONT_TO_SENSOR &&
            fabsf(before - current) < 8.0f &&
            fabsf(current - after) < 8.0f) {
            samples[i].ir_dist = (before + 2.0f * current + after) / 4.0f;
        }
        before = current;
    }
}

void clean_data(SensorData_t samples[], int count)
{
    int i;

    if (samples == NULL || count <= 0) {
        return;
    }

    // Apply the Lab 8 filter before replacing invalid IR readings with the range limit.
    filter_ir(samples, count);
    for (i = 0; i < count; ++i) {
        samples[i].s_dist = normalize_distance(samples[i].s_dist, PING_RANGE);
        samples[i].ir_dist = normalize_distance(samples[i].ir_dist, IR_RANGE);
    }

    // The existing object detector finds edges between constant-distance sections.
    flatten_sections(samples, count, 0);
    flatten_sections(samples, count, 1);
}
