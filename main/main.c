**
 * @name Main File
 * @brief Main file for PG4 Final Project
 * @author Max Miller, Miles Davis, Sarah Bui, Catherine Cave
 */

<<<<<<< HEAD
 #include "cliff.h"
 #include "lcd.h"
 #include "open_interface.h"
 #include "Timer.h"

 int main(void) {
     oi_t* cybot;

     cybot = oi_alloc();
     oi_init(cybot);

     timer_init();
     lcd_init();

     lcd_printf("Cliff test\nWaiting for base");

     oi_init(cybot);
     oi_setWheels(0, 0);

     while (1) {

         // Update sensor readings
         oi_update(&sensors);

         // Print raw sensor readings to UART
         cliff_print(&sensors);

         // Check for black tape (hole)
         if (sensors.cliffLeftSignal < BLACK_THRESHOLD ||
             sensors.cliffFrontLeftSignal < BLACK_THRESHOLD ||
             sensors.cliffFrontRightSignal < BLACK_THRESHOLD ||
             sensors.cliffRightSignal < BLACK_THRESHOLD) {

             lcd_printf("HOLE DETECTED!\nBlack tape");

         }

         // Check for white tape (boundary)
         else if (sensors.cliffLeftSignal > WHITE_THRESHOLD ||
                  sensors.cliffFrontLeftSignal > WHITE_THRESHOLD ||
                  sensors.cliffFrontRightSignal > WHITE_THRESHOLD ||
                  sensors.cliffRightSignal > WHITE_THRESHOLD) {

             lcd_printf("BOUNDARY!\nWhite tape");

         }

         // No tape detected
         else {
             lcd_printf("No tape detected");
         }
     }
 }
// #include "cliff.h"
// #include "lcd.h"
// #include "open_interface.h"
// #include "Timer.h"

// int main(void) {
//     oi_t* cybot;

//     oi_alloc(cybot);
//     oi_init(cybot);

//     timer_init();
//     lcd_init();

//     oi_init(cybot);
//     oi_setWheels(0, 0);

//     while (1) {

//         // Update the sensor readings
//         oi_update(cybot);

//         // Print raw infrared readings to UART
//         cliff_print(cybot);
//     }
// }
=======
>>>>>>> 1d9938a0a9776a41edfad649efa5f963e4306476
#include "cliff.h"
#include "lcd.h"
#include "open_interface.h"
#include "Timer.h"

<<<<<<< HEAD
int main(void) {
    oi_t* cybot;

    cybot = oi_alloc();
    oi_init(cybot);

    timer_init();
    lcd_init();

    oi_init(cybot);
    oi_setWheels(0, 0);

    while (1) {

        // Update the sensor readings
        oi_update(cybot);

        // Print raw infrared readings to UART
        cliff_print_lcd(cybot);
    }
=======
int main(void)
{
	oi_t *cybot;

	cybot = oi_alloc();
	oi_init(cybot);

	timer_init();
	lcd_init();

	lcd_printf("Cliff test\nWaiting for base");

	oi_init(cybot);
	oi_setWheels(0, 0);

	while (1)
	{

		// Update sensor readings
		oi_update(cybot);

		cliff_print_lcd(cybot);
		
	}
>>>>>>> 1d9938a0a9776a41edfad649efa5f963e4306476
}
