#ifndef CLIFF_H_
#define CLIFF_H_

#include "open_interface.h"

// Cliff sensor initialize function
void cliff_init(oi_t *cyBotPtr);

// Cliff sensor update function. 
// Call as much as possible.
void cliff_update();

#endif
