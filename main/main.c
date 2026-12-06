/**
 * @name Main File
 * @brief Main file for PG4 Final Project
 * @author Max Miller, Miles Davis, Sarah Bui, Catherine Cave
 */

#include "scan.h"
#include "open_interface.h"
#include "movement.h"
#include "timer.h"
#include "uart.h"
#include "lcd.h"
#include "cliff.h"
#include "button.h"


// Static state vars
static oi_t *CyBot;							// Store the open interface pointer for the CyBot
static int running;							// Boolean that determines if the main loop keeps running
static UART_Msg_t cmd;						// Store the most recent command info
static ScanMode_t last_mode = SCAN_NONE;	// Stores the last scan mode if the scan is interpted by moving


// Interrupt Vars
extern volatile char uart_flag;
extern volatile int button_event;

// Functional Prototypes
static void handle_commands();

int main(void) {
	// Initialize what's needed to display to the LCD
	timer_init();
	lcd_init();

	// Show initial message on the LCD
	lcd_printf("FINAL PROJECT\nPG4\n\nINITIALIZING...");

	// Initialize all remaining modules
	uart_init();
	scan_init();
	button_init();
	move_init(&CyBot);
	cliff_init(CyBot);

	// Uncomment to calibrate the servo's position
	// servo_cal();
	// adc_calibrate();     // Make sure to uncomment EN_CALIBRATE in adc.h to call this function 

	// Flag to allow the program to exit if ever needed
	// This currently is always true
	running = true;
	
	// Show that everything has been successfully setup on the LCD
	lcd_printf("FINAL PROJECT\nPG4\n\nREADY");

	// Wait 2 seconds
	timer_waitMillis(2000);

	// Prompt the user to press any button to continue
	// This is here since the charging base and carrying it triggers the cliff sensor
	// So we need to wait for the bot to by on the test field before the button is pressed.
	lcd_printf("FINAL PROJECT\nPG4\nPress ANY button to start!");
	
	// Wait for user to press a button
	while (!button_event);

	// Reset button flag
	button_event = 0;

	// Tell the user that we're now starting the main loop
	lcd_printf("FINAL PROJECT\nPG4\n\nStarting...");

	// Main loop
	while (running) {
		// If the CyBot is moving and the scanner is active, 
		// then stop the scanner until the bot is done moving
		if (move_get_state() != MS_STOP && scan_get_mode() != SCAN_NONE) {
			last_mode = scan_get_mode();

			// Stop scanning
			scan_stop();
		}

		// Call all update methods
		move_update();
		scan_update();
		cliff_update();
		
		// If the CyBot is not moving and we were scanning before it moved,
		// then start scanning again in the same mode as before
		if (move_get_state() == MS_STOP && last_mode != SCAN_NONE) {
			scan_start(last_mode);

			// Reset scan mode
			last_mode = SCAN_NONE;
		}

		// Update UART module, 
		// if it returns 0, then there isn't a complete function ready to act on
		// So continue the loop without acting on a command
		if (!uart_update())
			continue;

		// Get the command from UART module
		cmd = uart_read();

		// Debug statement to show the decoded command on the LCD
		// lcd_printf("CMD: %02X\nV1: %6.2f\nV2: %6.2f\nV3: %6.2f\n", cmd.cmd, cmd.val1, cmd.val2, cmd.val3);

		// Handle the command
		// Helper method to keep main more compact
		handle_commands();
	}

	// If the loop ever exits, 
	// we want to free the memory to prevent a leak.
	free(CyBot);
}

/**
 * @name Handle Manual Mode (Helper function for main)
 * @internal
 * 
 * @note All UART responses are derived from /docs/communication.md
 */
static void handle_commands() {
	// Switch based on the command ID
	switch (cmd.cmd) {
		// Map
		case UART_CMD_MAP:
			// Show command on LCD
			lcd_printf("FINAL PROJECT\nPG4\n\nMapping...");

			// If we're not already scanning, then start scanning continuously
			if (!scan_update()) {
				scan_start(SCAN_CONT);			// Start scaning continuously
				// scan_block();				// Scan blocking function
				// scan_around();				// Scan blocking function that scans 360 degrees
			}

			// Otherwise stop the scanning
			else {
				scan_stop();
			}

			// Send the response called for in the communication documentation
			uart_sendResp(0x86, 0x00);

			break;

		// Move Relative
		case UART_CMD_MV_REL:
			// Show command on LCD
			lcd_printf("FINAL PROJECT\nPG4\n\nMoving Forward...");

			// Move forward by the value.
			// If negative it will just go backward.
			move_forward(cmd.val1);

			// Send the response called for in the communication documentation
			uart_sendResp(0x80 | cmd.cmd, 0x00);
			
			break;

		// Turn Relative
		case UART_CMD_TN_REL:
			// Show command on LCD
			lcd_printf("FINAL PROJECT\nPG4\nTurning...");

			// Turn relative to the current angle of the cybot by the given number of degrees
			move_turn_rel(cmd.val1);

			// Send the response called for in the communication documentation
			uart_sendResp(0x80 | cmd.cmd, 0x00);
			
			break;

		// Move to position
		case UART_CMD_MV_TO:
			// Show command on LCD
			lcd_printf("FINAL PROJECT\nPG4\nMove to Position...");

			// Here we need to send the full position including heading
			// So we set the target position and angle (heading)
			move_set_target(cmd.val1, cmd.val2, cmd.val3);

			// Send the response called for in the communication documentation
			uart_sendResp(0x80 | cmd.cmd, 0x00);

			break;

		// Send current position
		case UART_CMD_POS:
			// Show command on LCD
			lcd_printf("FINAL PROJECT\nPG4\nSending position...");

			// Send the response called for in the communication documentation
			uart_sendPos(move_get_current_pos());

			break;

		// Return to start position
		case UART_CMD_HOME:
			// Show command on LCD
			lcd_printf("FINAL PROJECT\nPG4\nReturning home...");

			// Set the target as the origin
			move_set_target(0, 0, 0);

			// Send the response called for in the communication documentation
			uart_sendResp(0x80 | cmd.cmd, 0x00);

			break;
		
		// Return to start position
		case UART_CMD_OBJS:
			// Send the response called for in the communication documentation
			// This sends all of the objects to the Conductor
			scan_uart_send();

			break;

		// Ping once straight ahead (servo at 90) and send the distance to the first object in front
		case UART_CMD_DIST:
			// Show command on LCD
			lcd_printf("FINAL PROJECT\nPG4\nPinging in front...");

			// Distance (mm) from the front of the CyBot to the first object ahead
			double dist_ahead;

			// Get the distance directly in front of the bot, returning by paramater 
			scan_ahead(&dist_ahead);

			// Send the response called for in the communication documentation
			uart_sendDist((float)dist_ahead);

			break;

		case UART_CMD_DONE:
			lcd_printf("Arrived! Please take your food");

			// Stop scanning
			scan_stop();

			// Send the response called for in the communication documentation
			uart_sendResp(0x96, 0x00);
			break;

		default:
			break;
	}
}

