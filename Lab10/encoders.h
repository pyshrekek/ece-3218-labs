// Wheel encoders on the Pololu 3pi+ 32U4 (user's guide section 5.4).
//
// Each motor has a quadrature encoder with channels A and B. To save
// interrupt pins, the board XORs A and B together onto an interrupt pin and
// wires B to a plain input, so A = (A XOR B) XOR B:
//
//   side   A XOR B           B
//   left   PB4 (PCINT4)      PE2
//   right  PE6 (INT6)        PF0
//
// Every edge of A or B is one count: 12 counts per motor shaft turn, so
// 12 x gear ratio per wheel turn (Hyper 15:1, Standard 30:1, Turtle 75:1).
// Which way counts go when driving forward depends on the edition, so the
// maze code only uses how far each wheel has turned, not the sign.

#ifndef ENCODERS_H
#define ENCODERS_H

#include <stdint.h>

// Set up the pins and interrupts and enable interrupts globally.
void encoders_init(void);

// Set both counts to 0.
void encoders_reset(void);

// Counts since the last reset (either sign).
void encoders_read(int16_t *left, int16_t *right);

#endif // ENCODERS_H
