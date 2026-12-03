#ifndef ADC_H
#define ADC_H

// Enables the ADC calibration function
// #define EN_CALIBRATE

// Tells the init function we want to use hardware sampling in addition to software sampling
#define EN_HARDWARE_SAMPLING 

// cybot.h defines which cybot we're using globally, 
// we will load a specific calibration based on the defined CyBot
#include "cybot.h"

// The IR curves below were fit in cm, so their results are converted to mm
#define MM_PER_CM 10.0

// NOTE: "RMSE" stands for "Root mean square error"

#ifdef USE_CYBOT_17

// RMSE: 70.07
#define IR_DIST_A_COF 17700
#define IR_DIST_B_COF -0.8609

#elif defined(USE_CYBOT_03)

// RMSE: 1.595
#define IR_DIST_A_COF 72910
#define IR_DIST_B_COF -1.101

#else

#define IR_DIST_A_COF 17700
#define IR_DIST_B_COF -0.8609 // Default value

#endif


// Call before using the ADC
void adc_init(void);

// Read the current ADC Value
int adc_read(void);

// ADC convert raw ir_distance to a distance in *cm* (not mm, so we use existing coffefients)
float adc_get_dist(float ir_dist);


// Only define this if we enable calibration
#ifdef EN_CALIBRATE

// ADC Calibration function
void adc_calibrate(void);

#endif

#endif
