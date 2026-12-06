/**
 * @file ping.h
 * @author Max Miller
 * @brief Header file for controlling the Ping Sensor on the CyBot
 * @version 1.1
 */

#ifndef PING_H
#define PING_H

/**
 * @brief Initialize ping sensor on PB3 and setup timer
 */
void ping_init(void);

/**
 * @brief Sends a ping and blocks until the interrupt handler has captured both edges of the echo.
 * @pre must have called ping_init()
 * 
 * @returns the width of the echo pulse in clock cycles.
 */
int ping_read(void);

/**
 * @brief Returns how many times the timer has wrapped during an echo pulse.
 */
int ping_get_overflows(void);

/**
 * @brief Converts a pulse width in clock cycles (16 MHz) to milliseconds.
 */
float ping_cycles_to_ms(int cycles);

/**
 * @brief Converts a pulse width in clock cycles (16 MHz) to distance in mm.
 * @note The sound travels to the object and back, so the round trip is halved.
 */
float ping_cycles_to_mm(int cycles);


#endif
