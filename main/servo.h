#ifndef SERVO_H
#define SERVO_H

#include "cybot.h"

/**
 * Servo Initialize
 * @brief Sets up registers to make the PWM for the servo work
 * @details Configures PB5 to be controlled by Timer 1B in PWM mode
 */
void servo_init(void);

/**
 * Servo Move
 * @brief Move the servo to a specified angle
 * 
 * @param degrees any float; in range for 0.0 - 180.0 degrees.
 * @return pulse width used
 */
int servo_move(float degrees);

/**
 * Servo Calibrate
 * @brief Servo Calibration Function using the LCD and buttons
 * @note Will run forever, only call if calibrating servo
 */
void servo_cal(void);


// Saved min/max pulse lengths for specific CyBots
#ifdef USE_CYBOT_01

#define PWM_PULSE_MIN 232750
#define PWM_PULSE_MAX 1225000

#elif defined(USE_CYBOT_03)

#define PWM_PULSE_MIN 500554
#define PWM_PULSE_MAX 2178888

#elif defined(USE_CYBOT_04)

#define PWM_PULSE_MIN 500554
#define PWM_PULSE_MAX 2178888

#elif defined(USE_CYBOT_09)

#define PWM_PULSE_MIN 259000
#define PWM_PULSE_MAX 1246000

#elif defined(USE_CYBOT_11)

#define PWM_PULSE_MIN 295750
#define PWM_PULSE_MAX 1288000

#elif defined(USE_CYBOT_17)

#define PWM_PULSE_MIN 248500
#define PWM_PULSE_MAX 1204000

#elif defined(USE_CYBOT_20)

#define PWM_PULSE_MIN 441666
#define PWM_PULSE_MAX 2208333

#elif defined(USE_CYBOT_22)

#define PWM_PULSE_MIN 248500
#define PWM_PULSE_MAX 1267000

#elif defined(USE_CYBOT_24)

#define PWM_PULSE_MIN 253750
#define PWM_PULSE_MAX 1235500

#elif defined(USE_CYBOT_25)

#define PWM_PULSE_MIN 285250
#define PWM_PULSE_MAX 1246000


#elif defined(USE_CYBOT_26)

#define PWM_PULSE_MIN 311500
#define PWM_PULSE_MAX 1309000

#else

#define PWM_PULSE_MIN 750000	// 750μs
#define PWM_PULSE_MAX 2250000	// 2250μs

#endif

#endif
