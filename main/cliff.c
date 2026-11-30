#include "cliff.h"
#include "uart.h"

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
