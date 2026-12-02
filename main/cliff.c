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
void cliff_update(const oi_t *cyBot)  {
    /*
        Create a function that detects if the cybot is on a boundary
        pull data from the cliff boundaries 
        while the boundaries are triggered the function needs to collect the following data: 
            integer 1 if white 
            integer 2 if black
            x and y coordinates in relation to the cybot's staring location as the origin
    */ 

 // Current position of CyBot CENTER
Pos_t position = move_get_current_pos(); 

// Sensor readings
unsigned int sensors[4] = {
    cyBot ->cliffLeftSignal, 
    cyBot ->cliffFrontLeftSignal,
    cyBot ->cliffFrontRightSignal,
    cyBot ->cliffRightSignal
};
// Pt 1: store information and name variables
//distances from center of Cybot to individual cliff sensor 
double sensor_distance [4] = {
    LEFT_DISTANCE, 
    FRONT_LEFT_DISTANCE, 
    FRONT_RIGHT_DISTANCE, 
    RIGHT_DISTANCE
};
// angle of individual cliff sensor relative to x axis
double sensor_angle[4] = {
    LEFT_ANGLE,
    FRONT_LEFT_ANGLE,
    FRONT_RIGHT_ANGLE,
    RIGHT_ANGLE
};
// names of sensors for printing
char *sensor_names[4] = {
    "Left",
    "Front Left",
    "Front Right",
    "Right"
};
// Vairables used to loop through sensors and store detection type
int i;
int boundary_type;

//arrays to store coordinates of each sensor and track triggered sensors
double sensor_x[4];
double sensor_y[4];
int triggered[4] = {0,0,0,0};
int boundary_types[4] = {0,0,0,0};
int triggered_count = 0;

// Pt 2: Check each sensor individually and determine type of boundary.
// Makes sure it knows if more than one sensor is detecting boundary.
for (i = 0; i < 4; i++) {
    //determine boundary type
    //black tape = boundary type 2
    if (sensors[i] < BLACK_THRESHOLD){
        boundary_type = 2;
    }
    //white tape = boundary type 1
    else if (sensors[i] > WHITE_THRESHOLD) {
        boundary_type = 1;
    }
    //Neither boundary
    else { 
        continue;
    }

    //record sensors that detected boundaries
    triggered[i] =1; 
    triggered_count++;
    boundary_types[i] = boundary_type; 


    // Pt 3: calculate angle, x and y coords
    // calcuate angle relative to x axis
    #define PI 3.14159265

    double angle = (position.a + sensor_angle[i]) * (PI / 180.0);
    
    // calculate x coordinate of sensor 
    sensor_x[i] = position.x + sensor_distance[i] * cos(angle);

    //calculate y coordinate of sensor 
    sensor_y[i] = position.y + sensor_distance[i] * sin(angle);

} // end of first for Loop

//Pt 4: determine what coordinates should be sent and send through UART
    //Case 1: 2 triggered sensors = calculate midpoint
    if (triggered_count == 2){
        int first_sensor = -1;
        int second_sensor = -1;
        //find triggered sensors from saved array
        for (i = 0; i < 4; i++){
            if (triggered[i] == 1) {
                if (first_sensor == -1){
                    first_sensor = i;
                }
                else{
                    second_sensor = i;
                }
            }
        }
        // calculate midpoint
        double midpoint_x = (sensor_x[first_sensor] + sensor_x[second_sensor]) / 2.0;
        double midpoint_y = (sensor_y[first_sensor] + sensor_y[second_sensor]) / 2.0;

        // send midpoint through UART
         char str[150];

        snprintf(str, sizeof(str),
                "%s (Type %d) + %s (Type %d) | Midpoint X: %.2lf mm | Y: %.2lf mm\r\n",
                sensor_names[first_sensor],
                boundary_types[first_sensor],
                sensor_names[second_sensor],
                boundary_types[second_sensor],
                midpoint_x,
                midpoint_y);
        uart_sendStr(str);
    }
    // Case 2: 1 triggered sensor = individual corrdinates
    else if (triggered_count == 1){
        for (i = 0; i < 4; i++) {
            if (triggered[i] == 1){
                char str[120];

                snprintf(str, sizeof(str),
                         "Sensor: %s | Type: %d | X: %.2lf mm | Y: %.2lf mm\r\n",
                        sensor_names[i],
                        boundary_types[i],
                         sensor_x[i],
                        sensor_y[i]);

                uart_sendStr(str);
            }
        }
    }
    //Case 3: 3+ triggered sensors= individual coordinates
    else if (triggered_count > 2) {
        for (i = 0; i < 4; i++) {
            if (triggered[i] == 1) {
                char str[120];

                snprintf(str, sizeof(str),
                        "Sensor: %s | Type: %d | X: %.2lf mm | Y: %.2lf mm\r\n",
                        sensor_names[i],
                        boundary_types[i],
                        sensor_x[i],
                        sensor_y[i]);

                uart_sendStr(str);
            }
        }
    }
    //Case 4: 0 triggered sensors = nothing sent

    //Pt 5: format info and send to UART 
    //ORIGIONAL METHOD BEFORE NEW CASES

    // // put all info to one charater array to send through UART
    // char str[120];

    // snprintf(str, sizeof(str),
    //         "Sensor: %s | Type: %d | X Coord: %.1lf | Y Coord: %.2lf \r\n",
    //         sensor_names[i],
    //         boundary_type,
    //         sensor_x,
    //         sensor_y);

    // // send info through UART.
    // uart_sendStr(str);
     

}
