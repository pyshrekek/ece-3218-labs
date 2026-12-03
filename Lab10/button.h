#ifndef BUTTON_H
#define BUTTON_H

#include <stdint.h>

void button_a_init(void);

// 1 if button A is held down right now
uint8_t button_a_pressed(void);

// Wait for a full press and release of button A (debounced)
void button_a_wait(void);

// Wait until button A is released (debounced)
void button_a_wait_release(void);

#endif
