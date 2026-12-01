#ifndef CLIFF_H_
#define CLIFF_H_

#include "open_interface.h"

// print cliff readings from the latest open interface update
void cliff_print(const oi_t *cyBot);

// return true if any sensor reports a cliff
bool cliff_detector(const oi_t *cyBot);

// show one cliff flag per line on the lcd
void cliff_print_lcd(const oi_t *cyBot);

// detects cliff boundaries, records type, records current CyBot coords
void cliff_update(const oi_t *cyBot); 

#endif
