#include "cliff.h"
#include "lcd.h"
#include "uart.h"

bool cliff_detector(const oi_t *cyBot) {
    return cyBot->cliffLeft || cyBot->cliffFrontLeft ||
           cyBot->cliffFrontRight || cyBot->cliffRight;
}

void cliff_print(const oi_t *cyBot) {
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

void cliff_print_lcd(const oi_t *cyBot) {
    lcd_printf("L: %u\nFL: %u\nFR: %u\nR: %u",
               (unsigned int)cyBot->cliffLeft,
               (unsigned int)cyBot->cliffFrontLeft,
               (unsigned int)cyBot->cliffFrontRight,
               (unsigned int)cyBot->cliffRight);
}

#ifdef CLIFF_TEST
// use this entry point in place of the project main
int main(void) {
    oi_t cyBot = {0};

    timer_init();
    lcd_init();
    lcd_printf("Cliff test\nStarting...");
    oi_init(&cyBot);
    oi_setWheels(0, 0);

    while (1) {
        oi_update(&cyBot);
        cliff_print_lcd(&cyBot);
    }
}
#endif
