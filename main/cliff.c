#include "cliff.h"
#include "lcd.h"
#include "uart.h"
#include "movement.h"
#include <stdio.h>
#include <math.h>

// threshold for detecting black and while tape (holes and outside boundaries)
#define BLACK_THRESHOLD 100
#define WHITE_THRESHOLD 2600

//Distance from the center of the CyBot to each cliff sensor (mm) 
#define LEFT_DISTANCE 160.0 
#define FRONT_LEFT_DISTANCE 140.0
#define FRONT_RIGHT_DISTANCE 140.0
#define RIGHT_DISTANCE 160.0

// Sensor angles measured in relation to the horizontal diameter of the CyBot
//Converted to angles relative to the CyBots forward direction (x)
#define LEFT_ANGLE -80.0 // 10 degrees
#define FRONT_LEFT_ANGLE -10.0 // 80 degrees 
#define FRONT_RIGHT_ANGLE 10.0 // 100 degrees
#define RIGHT_ANGLE 80.0 //170 degrees

//array to format boundary info
char str[100];

bool cliff_detector(const oi_t *cyBot)
{

    return (cyBot->cliffLeftSignal < BLACK_THRESHOLD ||
            cyBot->cliffLeftSignal > WHITE_THRESHOLD ||

            cyBot->cliffFrontLeftSignal < BLACK_THRESHOLD ||
            cyBot->cliffFrontLeftSignal > WHITE_THRESHOLD ||

            cyBot->cliffFrontRightSignal < BLACK_THRESHOLD ||
            cyBot->cliffFrontRightSignal > WHITE_THRESHOLD ||

            cyBot->cliffRightSignal < BLACK_THRESHOLD ||
            cyBot->cliffRightSignal > WHITE_THRESHOLD);
}
void cliff_print(const oi_t *cyBot)
{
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

void cliff_print_lcd(const oi_t *cyBot)
{
    /*
   
    lcd_printf("L: %u\nFL: %u\nFR: %u\nR: %u",
               (unsigned int)cyBot->cliffLeftSignal,
               (unsigned int)cyBot->cliffFrontLeftSignal,
               (unsigned int)cyBot->cliffFrontRightSignal,
               (unsigned int)cyBot->cliffRightSignal);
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
}
void cliff_update()  {
    /*
        Create a function that detects if the cybot is on a boundary
        pull data from the cliff boundaries 
        while the boundaries are triggered the function needs to collect the following data: 
            integer 1 if white 
            integer 2 if black
            x and y coordinates in relation to the cybot's staring location as the origin
    */ 

}
