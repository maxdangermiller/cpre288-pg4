/**
 * @name Main File
 * @brief Main file for PG4 Final Project
 * @author Max Miller, Miles Davis, Sarah Bui, Catherine Cave
 */

#include "cliff.h"
#include "lcd.h"
#include "open_interface.h"
#include "Timer.h"

int main(void) {
    oi_t sensors = {0};

    timer_init();
    lcd_init();
    lcd_printf("Cliff test\nWaiting for base");

    oi_init(&sensors);
    oi_setWheels(0, 0);

    while (1) {
        cliff_print_lcd(&sensors);
        oi_update(&sensors);
    }
}
