#ifndef CLEAN_DATA_H
#define CLEAN_DATA_H

#include "scan.h"

/*
 * Clean an angle-ordered sweep in place. Angles are preserved and distances
 * are grouped into flat sections for scan_find_objs(). Pass the full sweep
 * so the filter can use the samples on both sides of an interior reading.
 * A null pointer or non-positive count is a no-op.
 */
void clean_data(SensorData_t samples[], int count);

#endif
