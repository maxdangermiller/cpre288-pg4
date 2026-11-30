/**
 * @name Main File
 * @brief Main file for PG4 Final Project
 * @author Max Miller, Miles Davis, Sarah Bui, Catherine Cave
 */

#include "scan.h"
#include "open_interface.h"
#include "movement.h"
#include "timer.h"
#include "cliff.h"
#include "uart.h"
#include "lcd.h"


// set false to run the final project
static const bool run_cliff_test = true;

static oi_t *cyBot;

static int running;
static UART_Msg_t cmd;


// Interrupt Vars
extern volatile char uart_flag;

// Functional Prototypes
static void handle_commands();

int main(void) {
    timer_init();
    lcd_init();

    if (run_cliff_test) {
        oi_t sensors = {0};

        lcd_printf("Cliff test\nStarting...");
        oi_init(&sensors);
        oi_setWheels(0, 0);

        while (1) {
            oi_update(&sensors);
            cliff_print_lcd(&sensors);
        }
    }

    lcd_printf("FINAL PROJECT\nPG4\n\nINITIALIZING...");

    uart_init();
    scan_init();
    move_init(&cyBot);
    
    running = true;
    
    lcd_printf("FINAL PROJECT\nPG4\n\nREADY");

    while (running) {
        move_update();
        scan_update();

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

    switch (cmd.cmd) {
        // Map
        case UART_CMD_MAP:
            // scan_start(SCAN_ONCE);
            scan_block();
            // scan_arround();
            uart_sendResp(0x86, 0x00);
            break;

        // Move Relitive
        case UART_CMD_MV_REL:
            move_forward(cmd.val1);
            uart_sendResp(0x80 | cmd.cmd, 0x00);
            break;

        // Turn Relitive
        case UART_CMD_TN_REL:
            move_turn_rel(cmd.val1);
            uart_sendResp(0x80 | cmd.cmd, 0x00);
            break;

        // Move to position
        case UART_CMD_MV_TO:
            move_set_target_position(cmd.val1, cmd.val2);
            move_set_target_angle(cmd.val3);
            uart_sendResp(0x80 | cmd.cmd, 0x00);
            break;

        // Send current position
        case UART_CMD_POS:
            uart_sendPos(move_get_current_pos());

            break;

        // Return to start position
        case UART_CMD_HOME:
            move_set_target(0, 0, 0);
            uart_sendResp(0x80 | cmd.cmd, 0x00);
            break;
        
        // Return to start position
        case UART_CMD_OBJS:
            scan_uart_send();
            break;

        default:
            break;
    }
}

