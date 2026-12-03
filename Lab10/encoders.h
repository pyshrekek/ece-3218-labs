//   side   A XOR B        B
//   left   PB4 (PCINT4)   PE2
//   right  PE6 (INT6)     PF0

#ifndef ENCODERS_H
#define ENCODERS_H

#include <stdint.h>

// Set up the pins and interrupts and enable interrupts globally
void encoders_init(void);

void encoders_reset(void);

// Counts since the last reset (either sign)
void encoders_read(int16_t *left, int16_t *right);

#endif
