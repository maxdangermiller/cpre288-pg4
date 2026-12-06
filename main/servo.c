/**
 * @file servo.c
 * @headerfile servo.h
 * @author Max Miller, Miles Davies
 * @brief Controls the servo on the Cybot
 * @version 0.1
 */

#include "servo.h"
#include <inc/tm4c123gh6pm.h>
#include <stdint.h>
#include "Timer.h"
#include "math.h"
#include "lcd.h"
#include "button.h"

#define PB5_BITMASK 1 << 5		// Bitmask for Port B, Pin 5
#define PWM_PERIOD 10000000 	// 10ms per period in ns
#define CLOCK_TICK_TIME 62.5	// 62.5ns per tick

// Calculate the clock period
const static int CLOCK_PERIOD = (int)(PWM_PERIOD / CLOCK_TICK_TIME);

static int servo_pulse_min = PWM_PULSE_MIN;			// Servo min pulse for 0 degrees 	(loaded from header)
static int servo_pulse_max = PWM_PULSE_MAX;			// Servo max pulse for 180 degrees	(loaded from header)

// Large out of bound number so we promote waiting the appropriate amount of time
static float servo_last_pos = 360.0;

// Button Interrupt Vars for calibration
extern volatile int button_event;
extern volatile int button_num;


/**
 * Servo Initialize
 * @brief Sets up registers to make the PWM for the servo work
 * @details Configures PB5 to be controlled by Timer 1B in PWM mode
 */
void servo_init(void) {
	static uint8_t initialized = 0;			// Store if we've already initialized as a static var for this function

	if (initialized) { return; }			// If we have already initialized then don't do it again

	SYSCTL_RCGCGPIO_R |= 0b10;				// Enable GPIO Port B's Clock
	while ((SYSCTL_PRGPIO_R & 0b10) == 0);	// Wait for Port B's clock to start

	SYSCTL_RCGCTIMER_R |= 0b10;			    // Enable Clock for Timer 1
	while ((SYSCTL_PRTIMER_R & 0b10) == 0);	// Wait for Timer 1's clock to start

	GPIO_PORTB_DEN_R |= PB5_BITMASK;		// Enable PB5
	GPIO_PORTB_AFSEL_R |= PB5_BITMASK;      // Set PB5 to use alternate function
	GPIO_PORTB_PCTL_R &= ~0xF00000;			// Reset PCTL for PB5
	GPIO_PORTB_PCTL_R |= 0x700000;			// Connect PB5 to T1CCP1


	// Datasheet page 725 and 744 in textbook
	TIMER1_CTL_R &= 0x100;					// Turn off Timer 1B
	TIMER1_CFG_R = 0x4;						// Use 16 bit timers
	TIMER1_TBMR_R |= 0b1010;				// Periodic Timer mode, PWM mode is enabled.
	TIMER1_TBMR_R &= ~0b1;					// Periodic Timer mode, PWM mode is enabled.
	TIMER1_CTL_R &= ~(1 << 14);				// PWM not inverted

	TIMER1_TBILR_R = CLOCK_PERIOD;			// Period small 2 bytes
	TIMER1_TBPR_R =  CLOCK_PERIOD >> 16;	// Period large 2 bytes
	
	servo_move(90.0);						// Load default position

	TIMER1_CTL_R |= 0x100;					// Turn on Timer 1B

	initialized = 1;						// Set the initialized flag to true
}


/**
 * @brief Move the servo to a specified angle
 * 
 * @param degrees any float; in range for 0.0 - 180.0 degrees.
 * @return pulse width used
 */
int servo_move(float degrees) {
	// Commented to allow positions outside of the normal limits for calibration
	// if 		(degrees < 0.0) 	{ degrees = 0.0; 	}
	// else if (degrees > 180.0) 	{ degrees = 180.0; 	}


	int pulse_length = (degrees / 180.0) * (servo_pulse_max - servo_pulse_min) + servo_pulse_min;
	int low = (PWM_PERIOD - pulse_length) / CLOCK_TICK_TIME;

	// Textbook page 766
	TIMER1_TBMATCHR_R = low; 		// Length of Low Pulse
	TIMER1_TBPMR_R = low >> 16;		// Length of Low pulse (large 2 bytes)

	// calculate the change in position
	float pos_delta = fabs(servo_last_pos - degrees);

	// Set the last position to be the new position
	servo_last_pos = degrees;

	// Wait 8 times the change in position plus a base 50 millisecond time
	timer_waitMillis((int)(8.0 * pos_delta) + 50);

	// Return the pulse length for debugging
	return pulse_length;
}


/**
 * @brief Servo Calibration Function using the LCD and buttons
 * @note Will run forever, only call if calibrating servo
 */
void servo_cal(void) {
	static char dir_str[4];

	// Initialize all the peripherals we need
	timer_init();
	lcd_init();
	servo_init();
	button_init();
	
	int dir = 1;			// Default the direction to counter-clockwise
	float angle = 90.0;		// Start at 90 degrees

	
	int pulse = servo_move(angle);		// Move to the initial position

	// Keep going forever.
	while (1) {
		// If the direction is positive then we're going counter-clockwise
		if (dir > 0) 	{ strcpy(dir_str, "CCW");	}

		// Otherwise we're going clockwise
		else 			{ strcpy(dir_str, "CW");	}

		// Show direction and match pluse length on the screen
        lcd_printf("Direction: %s\nMatch: %d", dir_str, pulse);

		// If a button is pressed, handle it
		if (button_event) {
			button_event = 0;				// Reset button flag
			
			switch (button_num) {
				case 1:
					angle += dir * 1.0;		// Rotate in the current direction by 1 degree
					break;
				case 2:
					angle += dir * 5.0;		// Rotate in the current direction by 5 degrees
					break;
				case 3:
					dir = -dir;				// Reverse the current direction
					break;
				case 4:						// Move to extreme
					if (dir > 0) {			// If direction is counter-clockwise then
						angle = 180.0;		// Move to 180 degrees
						break;
					}
					angle = 0.0;			// Otherwise move to 0 degrees
					break;
			}

			// Move the servo to the new position and save the match pulse length to display
			pulse = servo_move(angle);
		}
	}
}
