/**
 * @name Main File
 * @brief Main file for CprE 288 Lab 11
 * @author Max Miller, Miles Davis, Sarah Bui, Catherine Cave
 */

#include "scan.h"
#include "open_interface.h"
#include "movement.h"
#include "timer.h"
#include "uart.h"
#include "lcd.h"


static double dist_ahead;
static oi_t *cyBot;
static char str[100];


static enum { MODE_AUTO = 0, MODE_MAN = 1 } ctrl_mode;

static int running;
static UART_Msg_t cmd;


// Interrupt Vars
extern volatile char uart_flag;

// Functional Prototypes
static void handle_manual_mode();
static void move_to_object();
static void get_pos();
static void return_to_home();
static void send_help();

int main(void) {
    timer_init();
    lcd_init();

    lcd_printf("FINAL PROJECT\nPG4\n\nINITIALIZING...");

    uart_init();
    scan_init();
    move_init(&cyBot);
    
    running = true;
    ctrl_mode = MODE_MAN;
    
    lcd_printf("FINAL PROJECT\nPG4\n\nREADY");

    while (running) {
        move_update();
        scan_update();

        if (uart_update()) {
            cmd = uart_read();

            lcd_printf("CMD: %02X\nV1: %6.2f\nV2: %6.2f\nV3: %6.2f\n", cmd.cmd, cmd.val1, cmd.val2, cmd.val3);
        }
        else {
            cmd.cmd = 0x00;
        }
        handle_manual_mode();
    }

    free(cyBot);
}

/**
 * @name Handle Manual Mode
 */
static void handle_manual_mode() {
    if (ctrl_mode != MODE_MAN) { return; }

    switch (cmd.cmd) {
        // Map
        case 'm':
            // scan_start(SCAN_ONCE);
            // scan_block();
            scan_arround();
            break;

        // Move Relitive
        case UART_CMD_MV_REL:
            if (cmd.val1 > 0) {
                move_forward(cmd.val1);
            }
            else {
                move_backward(cmd.val1);
            }
            break;

        // Turn Relitive
        case UART_CMD_TN_REL:
            move_turn_rel(cmd.val1);
            break;

        // Move to position
        case UART_CMD_MV_TO:
            move_set_target_position(cmd.val1, cmd.val2);
            move_set_target_angle(cmd.val3);
            break;

        // Send current position
        case UART_CMD_POS:
            // TODO: Implement get pos
            // get_pos(cyBot);
            break;

        // Return to start position
        case UART_CMD_HOME:
            return_to_home(cyBot);
            break;

        default:
            break;
    }
}


/**
 * @name move_to_object
 * @brief Moves within 5cm of the closest object
 */
static void move_to_object() {

	// sprintf(str, "Sound Distance(cm)\r\n");
    // uart_sendStr(str);
    // sprintf(str, "%f\r\n", dist_ahead);
    // uart_sendStr(str);

    sprintf(str, "Moving towards object in front of cybot\r\n");
    int buffer = 2; //adjust how much space between Cybot and object, in cm
    move_forward((int)((dist_ahead - buffer)*10)); 

    dist_ahead = 0; // Reset to make sure we can't move to object multiple times
}


/**
 * @name Get Pos
 * @brief Get position and send it over UART
 */
static void get_pos() {
    Pos_t pos = move_get_current_pos();

    sprintf(str, "(%6.2lf, %6.2lf, %6.2lf)\r\n", pos.x, pos.y, pos.a);
    uart_sendStr(str);
}


/**
 * @name Return to Home
 * @brief Go back to the origin
 */
static void return_to_home() {
    move_set_target(0, 0, 0);
}


static void send_help() {
    /*
    UART COMMANDS:

    M: MAP
    P: MAP & POINT
    W: Forward
    A: Left
    S: Backward
    D: Right
    Q: GET CURRENT POSITION
    R: RETURN TO START POINT
    E: EXIT
    */
    uart_sendStr("\r\nUART COMMANDS: \r\n");
    uart_sendStr("--------------------------------------------------\r\n");
    uart_sendStr("T: Toggle control mode between auto and manual\r\n");
    uart_sendStr("M: MAP\r\n");
    uart_sendStr("C: Move within 5cm of object directly in front\r\n");
    uart_sendStr("W: Forward\r\n");
    uart_sendStr("A: Left\r\n");
    uart_sendStr("S: Backward\r\n");
    uart_sendStr("D: Right\r\n");
    uart_sendStr("Q: GET CURRENT POSITION\r\n");
    uart_sendStr("R: RETURN TO START POINT\r\n");
    uart_sendStr("E: EXIT\r\n\r\n");
}
