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
static oi_t *cyBot;
static int running;
static UART_Msg_t cmd;
static ScanMode_t last_mode = SCAN_NONE;


// Interrupt Vars
extern volatile char uart_flag;
extern volatile int button_event;

// Functional Prototypes
static void handle_commands();

int main(void) {
    // Initialize what's needed to display to the LCD
    timer_init();
    lcd_init();

    lcd_printf("FINAL PROJECT\nPG4\n\nINITIALIZING...");

    uart_init();
    scan_init();
    button_init();
    move_init(&cyBot);
    cliff_init(cyBot);

    // servo_cal();
    
    running = true;
    
    lcd_printf("FINAL PROJECT\nPG4\n\nREADY");

    timer_waitMillis(2000);

    lcd_printf("FINAL PROJECT\nPG4\nPress ANY button to start!");
    
    while (!button_event);

    button_event = 0;

    lcd_printf("FINAL PROJECT\nPG4\n\nStarting...");

    while (running) {
        if (move_get_state() != MS_STOP && scan_get_mode() != SCAN_NONE) {
            last_mode = scan_get_mode();
            scan_start(SCAN_NONE);
        }
        
        move_update();
        scan_update();
        cliff_update();
 
        if (move_get_state() == MS_STOP && last_mode != SCAN_NONE) {
            scan_start(last_mode);
            last_mode = SCAN_NONE;
        }

        if (uart_update()) {
            cmd = uart_read();

            lcd_printf("CMD: %02X\nV1: %6.2f\nV2: %6.2f\nV3: %6.2f\n", cmd.cmd, cmd.val1, cmd.val2, cmd.val3);
            handle_commands();
        }
    }

    free(cyBot);
}

/**
 * @name Handle Manual Mode
 */
static void handle_commands() {
    double dist_ahead;      // Distance (mm) from the front of the CyBot to the first object ahead

    switch (cmd.cmd) {
        // Map
        case UART_CMD_MAP:
            lcd_printf("FINAL PROJECT\nPG4\n\nMapping...");
            uart_sendResp(0x86, 0x00);
            if (!scan_update()) {
                scan_start(SCAN_CONT);
            }
            
            // scan_block();
            // scan_arround();
            break;

        // Move Relative
        case UART_CMD_MV_REL:
            lcd_printf("FINAL PROJECT\nPG4\n\nMoving Forward...");
            move_forward(cmd.val1);
            uart_sendResp(0x80 | cmd.cmd, 0x00);
            
            break;

        // Turn Relative
        case UART_CMD_TN_REL:
            lcd_printf("FINAL PROJECT\nPG4\n\nTurning...");
            move_turn_rel(cmd.val1);
            uart_sendResp(0x80 | cmd.cmd, 0x00);
            
            break;

        // Move to position
        case UART_CMD_MV_TO:
            lcd_printf("FINAL PROJECT\nPG4\n\nMove to Position...");
            move_set_target_position(cmd.val1, cmd.val2);
            move_set_target_angle(cmd.val3);
            uart_sendResp(0x80 | cmd.cmd, 0x00);
            break;

        // Send current position
        case UART_CMD_POS:
            lcd_printf("FINAL PROJECT\nPG4\n\nSending position...");
            uart_sendPos(move_get_current_pos());

            break;

        // Return to start position
        case UART_CMD_HOME:
            lcd_printf("FINAL PROJECT\nPG4\n\nReturning home...");
            move_set_target(0, 0, 0);
            uart_sendResp(0x80 | cmd.cmd, 0x00);
            break;
        
        // Return to start position
        case UART_CMD_OBJS:
            lcd_printf("FINAL PROJECT\nPG4\n\nReturning home...");
            scan_uart_send();
            break;

        // Ping once straight ahead (servo at 90) and send the distance to the first object in front
        case UART_CMD_DIST:
            scan_ahead(&dist_ahead);
            uart_sendDist((float)dist_ahead);
            break;

        case UART_CMD_DONE:
            lcd_printf("Arrived! Please take your food");
            uart_sendResp(0x96, 0x00);
            break;

        default:
            break;
    }
}

