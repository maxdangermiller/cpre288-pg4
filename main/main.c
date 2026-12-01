/**
 * @name Main File
 * @brief Main file for PG4 Final Project
 * @author Max Miller, Miles Davis, Sarah Bui, Catherine Cave
 */

#include "cliff.h"
#include "lcd.h"
#include "open_interface.h"
#include "Timer.h"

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
}
