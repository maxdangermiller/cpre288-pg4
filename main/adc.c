#include "adc.h"

#include <inc/tm4c123gh6pm.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include "Timer.h"

/**
 * @brief Initialize ADC for IR sensor
 * 
 */
void adc_init(void) {
    //  AIN10 on PB4 - using ADC0 and SS0

    /**
     * 1.   Enable the ADC clock using the RCGCADC register (see page 352).
     *
     * 2.   Enable the clock to the appropriate GPIO modules via the RCGCGPIO register (see page 340).
     *      To find out which GPIO ports to enable, refer to â€œSignal Descriptionâ€� on page 801.
     *
     * 3.   Set the GPIO AFSEL bits for the ADC input pins (see page 671). To determine which GPIOs to
     *      configure, see Table 23-4 on page 1344.
     *
     * 4.   Configure the AINx signals to be analog inputs by clearing the corresponding DEN bit in the
     *      GPIO Digital Enable (GPIODEN) register (see page 682).
     *
     * 5.   Disable the analog isolation circuit for all ADC input pins that are to be used by writing a 1 to
     *      the appropriate bits of the GPIOAMSEL register (see page 687) in the associated GPIO block.
     *
     * 6.   If required by the application, reconfigure the sample sequencer priorities in the ADCSSPRI
     *      register. The default configuration has Sample Sequencer 0 with the highest priority and Sample
     *      Sequencer 3 as the lowest priority.
     */
    SYSCTL_RCGCADC_R |= SYSCTL_RCGCADC_R0;           // Enable ADC0's CLOCK
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGC2_GPIOB;          // Enable GPIO Port B's Clock

    GPIO_PORTB_AFSEL_R |= 0b00010000;   // Select Alternate Function for PB4
    GPIO_PORTB_PCTL_R &= ~GPIO_PCTL_PB4_M;      // Reset PCTL Register for Port B Pin 4

    GPIO_PORTB_DEN_R &= ~0b00010000;    // Disable digital function on Port B Pin 4

    GPIO_PORTB_AMSEL_R = 0b00010000;    // Disable all analog function on port b except for pin 4

    GPIO_PORTB_ADCCTL_R = 0x0;          // Set Port B to use ADC0

    /**
     *
     * Configuration of the sample sequencers (13.4.2 pg 818)
     *
     *
     * 1.   Ensure that the sample sequencer is disabled by clearing the corresponding
     *      ASENn bit in the ADCACTSS register (page 821). Programming of the sample sequencers is allowed
     *      without having them enabled. Disabling the sequencer during programming prevents
     *      erroneous execution if a trigger event were to occur during the configuration process.
     *
     * 2.   Configure the trigger event for the sample sequencer in the ADCEMUX register.
     *
     * 3.   When using a PWM generator as the trigger source, use the ADC Trigger Source Select
     *      (ADCTSSEL) register to specify in which PWM module the generator is located. The default
     *      register reset selects PWM module 0 for all generators.
     *
     * 4.   For each sample in the sample sequence, configure the corresponding input source in the
     *      ADCSSMUXn register.
     *
     * 5.   For each sample in the sample sequence, configure the sample control bits in the corresponding
     *      nibble in the ADCSSCTLn register. When programming the last nibble, ensure that the END bit
     *      is set. Failure to set the END bit causes unpredictable behavior.
     *
     * 6.   If interrupts are to be used, set the corresponding MASK bit in the ADCIM register.
     *
     * 7.   Enable the sample sequencer logic by setting the corresponding ASENn bit in the ADCACTSS
     *      register.
     */


    ADC0_ACTSS_R &= ~ADC_ACTSS_ASEN3;       // disable Sample Sequencer 3

    // ADC0_EMUX_R &= ~ADC_EMUX_EM0_M;      // Select software trigger
    ADC0_EMUX_R = ADC_EMUX_EM3_PROCESSOR;   // Select default trigger

    ADC0_SSMUX3_R |= 0xA;                   // set first sample to come from PB4

    ADC0_SSCTL3_R |= 0x6;                   // Stop after first sample (since theres only ch0 that we're reading from)

#ifdef EN_HARDWARE_SAMPLING
    ADC0_SAC_R = ADC_SAC_AVG_16X;           // Setup hardware averaging (See page 847)
#endif

    ADC0_ACTSS_R |= ADC_ACTSS_ASEN3;        // enable Sample Sequencer 3 (step 7)
}


/**
 * @brief Compares two numbers. Similar to compareTo() in Java
 * Was used by adc_read(), but it's now deprecated
 * @deprecated
 * 
 * @param a number 1
 * @param b number 2
 * @return a < b: -1,   a > b: 1, a == b: 0
 */
static int compare_ints(const void *a, const void *b) {
    int arg1 = *(const int *)a;
    int arg2 = *(const int *)b;

    if (arg1 < arg2) return -1;
    if (arg1 > arg2) return 1;
    return 0;
}

/**
 * @brief Read IR sensor value using ADC
 * 
 * @return int IR sensor value in 12 bits (0-4095)
 */
int adc_read(void) {
    static int i;
    // static int d[64];
    static int t;

    t = 0;

    for (i = 0; i < 64; i++) {
        ADC0_PSSI_R |= ADC_PSSI_SS3; // trigger conversion in SS3

        // Wait for sample sequencer conversion to be ready
        while((ADC0_RIS_R & ADC_PSSI_SS3) == 0);

        // Add this sample to the total
        t += ADC0_SSFIFO3_R;

        // Clear the interrupt
        ADC0_ISC_R |= ADC_ISC_IN3;
    }

    // Old method of cleaning data was using a sort and then pruning samples, 
    // but the total method is more reliable, so we're now using that instead
    // qsort(d, 64, sizeof(int), compare_ints);

    return t / 64;
}


/**
 * @brief Get Distance conversion for IR
 * 
 * @param ir_dist measured IR distance (0-4095)
 * @return float distance (mm), or -1.0 if out of reliable range
 */
float adc_get_dist(float ir_dist) {
    // If the distance is less than 5.0, 
    // then it is out of the reliable range, so return -1.0
    if (fabs(ir_dist) <= 5.0) {
        return -1.0;
    }
    // dist = a * ir_dist^b
    return IR_DIST_A_COF * pow(ir_dist, IR_DIST_B_COF) * MM_PER_CM;
}


// We don't need these dependencies in adc unless we are calibrating
// So the EN_CALIBRATE macro in adc.h must be uncommented if we want adc_calibrate to be defined
#ifdef EN_CALIBRATE

#include "button.h"
#include "uart.h"
#include "lcd.h"
#include "servo.h"
#include "scan.h"
#include "ping.h"

// Since the calibration relies on the buttons, 
// we need to get the interrupt flag for it from button.h
extern volatile int button_event;

/**
 * Calibrate IR Distance
 */
void adc_calibrate(void) {
    #define DIST_COUNT 10        // Distances
    #define SAMP_COUNT 5         // Samples

    // Array to store each of the samples we collet
    static SensorData_t calibration_data[DIST_COUNT * SAMP_COUNT];

    // String for sending info over uart
    static char str[50];

    // Floats to store the ping and IR distances
    float sound, ir;

    // Iterators for loops
    int i,j;

    // Initialize everything we require for this function in case it hadn't already been done  
    uart_init();
    timer_init();
    lcd_init();
    button_init();
    adc_init();
    servo_init();
    ping_init();

    // Let the UART client know that we're starting the IR Calibration
    sprintf(str, "\r\nStarting IR Calibration\r\n\r\n");
    uart_sendStr(str);
    
    // Set servo to point straight ahead
    servo_move(90.0);

    // Loop through each of the distance samples
    for (i = 0; i < DIST_COUNT; i++) {
        // Send instruction to the UART Client
        uart_sendStr("\r\nPlace IR Sensor At a new distance between 9cm and 50cm (press and button to measure)\r\n");

        // While no buttons have been pressed
        while (!button_event) {
            // We switched everything to mm, but for calibration do it in CM to retain existing coefficients
            
            // Get the current ping distance
            sound = ping_cycles_to_mm(ping_read()) / MM_PER_CM;

            // Display the ping distance on the display and the sample number
            lcd_printf("Cur Dist of %6.2lfcm\n\nSample #%1d", sound, i+1);

            // Send the distance to the UART client
            // Uses the carriage return to write over the previous line
            sprintf(str, "\rCurrently measuring distance of %6.2lfcm", sound);
            uart_sendStr(str);
        }

        // Send a new line to the UART client
        uart_sendStr("\r\n");


        // Read the IR sensor SAMP_COUNT number of times
        for (j = 0; j < SAMP_COUNT; j++) {
            // Store each sample in the calibration_data for external regression
            calibration_data[SAMP_COUNT * i + j].ir_dist = adc_read();
            calibration_data[SAMP_COUNT * i + j].s_dist = ping_cycles_to_mm(ping_read()) / MM_PER_CM;
        }

        timer_waitMillis(50); // Debounce

        // Reset button press flag so we're ready for the next sample
        button_event = 0;
    }

    // Show "DONE" on the LCD
    lcd_printf("DONE\n");

    // Let the uart client know that we're done
    sprintf(str, "All Data Collected. Sending Data in csv format.\r\n\r\n");
    uart_sendStr(str);

    // Send over csv format header
    sprintf(str, "sample #,ir,sound\r\n");
    uart_sendStr(str);

    // Send over csv formatted data
    for (i = 0; i < DIST_COUNT * SAMP_COUNT; i++) {
        sprintf(str, "%2d, %4d, %6.1f\r\n", i, calibration_data[i].ir_dist, calibration_data[i].s_dist);
        uart_sendStr(str);
    }

    // Now send the sound column to UART (used for Vanier Analysis regression)
    uart_sendStr("sound\r\n");

    for (i = 0; i < DIST_COUNT * SAMP_COUNT; i++) {
        sprintf(str, "%6.1f\r\n", calibration_data[i].s_dist);
        uart_sendStr(str);
    }

    // Finally send the IR column to UART (used for Vanier Analysis regression)
    uart_sendStr("IR\r\n");

    for (i = 0; i < DIST_COUNT * SAMP_COUNT; i++) {
        sprintf(str, "%4d\r\n", calibration_data[i].ir_dist);
        uart_sendStr(str);
    }

    // Send a final finished message to uart
    sprintf(str, "\r\nCalibration Finished.\r\n");
    uart_sendStr(str);

}

#endif
