#include "cliff.h"
#include "lcd.h"
#include "uart.h"

#define BLACK_THRESHOLD 100
#define WHITE_THRESHOLD 2600

<<<<<<< HEAD
bool cliff_detector(const oi_t *cyBot) {
=======
bool cliff_detector(const oi_t *cyBot)
{
>>>>>>> 1d9938a0a9776a41edfad649efa5f963e4306476

    return (cyBot->cliffLeftSignal < BLACK_THRESHOLD ||
            cyBot->cliffLeftSignal > WHITE_THRESHOLD ||

            cyBot->cliffFrontLeftSignal < BLACK_THRESHOLD ||
            cyBot->cliffFrontLeftSignal > WHITE_THRESHOLD ||

            cyBot->cliffFrontRightSignal < BLACK_THRESHOLD ||
            cyBot->cliffFrontRightSignal > WHITE_THRESHOLD ||

            cyBot->cliffRightSignal < BLACK_THRESHOLD ||
            cyBot->cliffRightSignal > WHITE_THRESHOLD);
}
<<<<<<< HEAD
void cliff_print(const oi_t *cyBot) {
=======
void cliff_print(const oi_t *cyBot)
{
>>>>>>> 1d9938a0a9776a41edfad649efa5f963e4306476
    char str[100];

    // print the raw signal then the flag for each sensor
    snprintf(str, sizeof(str),
             "Cliff signal/flag: L=%u/%u FL=%u/%u FR=%u/%u R=%u/%u\r\n",
             (unsigned int)cyBot->cliffLeftSignal,
             (unsigned int)cyBot->cliffLeft,
             (unsigned int)cyBot->cliffFrontLeftSignal,
             (unsigned int)cyBot->cliffFrontLeft,
             (unsigned int)cyBot->cliffFrontRightSignal,
             (unsigned int)cyBot->cliffFrontRight,
             (unsigned int)cyBot->cliffRightSignal,
             (unsigned int)cyBot->cliffRight);
    uart_sendStr(str);
}

<<<<<<< HEAD
void cliff_print_lcd(const oi_t *cyBot) {
    lcd_printf("L: %d\nFL: %d\nFR: %d\nR: %d",
=======
void cliff_print_lcd(const oi_t *cyBot)
{
    /*
   
    lcd_printf("L: %u\nFL: %u\nFR: %u\nR: %u",
>>>>>>> 1d9938a0a9776a41edfad649efa5f963e4306476
               (unsigned int)cyBot->cliffLeftSignal,
               (unsigned int)cyBot->cliffFrontLeftSignal,
               (unsigned int)cyBot->cliffFrontRightSignal,
               (unsigned int)cyBot->cliffRightSignal);
<<<<<<< HEAD
=======
    */

    // Check for black tape (hole)
    if (cyBot->cliffLeftSignal < BLACK_THRESHOLD ||
        cyBot->cliffFrontLeftSignal < BLACK_THRESHOLD ||
        cyBot->cliffFrontRightSignal < BLACK_THRESHOLD ||
        cyBot->cliffRightSignal < BLACK_THRESHOLD)
    {
    
        lcd_printf("HOLE DETECTED!\nBlack tape");
    }
    
    // Check for white tape (boundary)
    else if (cyBot->cliffLeftSignal > WHITE_THRESHOLD ||
            cyBot->cliffFrontLeftSignal > WHITE_THRESHOLD ||
            cyBot->cliffFrontRightSignal > WHITE_THRESHOLD ||
            cyBot->cliffRightSignal > WHITE_THRESHOLD)
    {
    
        lcd_printf("BOUNDARY!\nWhite tape");
    }
    
    // No tape detected
    else
    {
        lcd_printf("No tape detected");
    }
>>>>>>> 1d9938a0a9776a41edfad649efa5f963e4306476
}
