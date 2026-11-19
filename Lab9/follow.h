// PID steering for the line follower. No hardware access, so it can be
// tested on a PC.
//
// The error is the line position x from line_position(), in tenths of a
// mm (+ = line right of center). A positive correction speeds up the left
// wheel and slows the right one, turning the robot toward the line:
//
//   correction = (KP*e + KI*sum(e)/100 + KD*slope) / FOLLOW_GAIN_DIV
//   slope      = (e - e from FOLLOW_D_WINDOW loops ago) / FOLLOW_D_WINDOW
//   left  = base_left  + correction
//   right = base_right - correction
//
// The slope is the average change per loop over the window, so KD means the
// same as a plain one-loop difference but with much less sensor noise.
//
// Both speeds are clamped to [speed_min, speed_max], which must stay inside
// the motor driver's -255..255 so OCR1A/OCR1B can't overflow or underflow.

#ifndef FOLLOW_H
#define FOLLOW_H

#include <stdint.h>

// Gains are divided by this, so KP = 32 means 0.5 PWM step per 0.1 mm.
#define FOLLOW_GAIN_DIV  64

// Error used when the line is lost: past the outer sensor, on the side the
// line was last seen, so the robot keeps turning back toward it.
#define FOLLOW_LOST_X    300

// Limit on the integral sum (in 0.1 mm x loops) to stop wind-up.
#define FOLLOW_I_LIMIT   20000

// Loops the D term looks back over (8 x ~2.5 ms = ~20 ms)
#define FOLLOW_D_WINDOW  8

typedef struct {
    int16_t kp, ki, kd;           // gains, each divided by FOLLOW_GAIN_DIV
    int16_t base_left;            // straight-ahead PWM duty, 0-255 (SL)
    int16_t base_right;           // straight-ahead PWM duty, 0-255 (SR)
    int16_t speed_min;            // lowest wheel speed (negative = reverse)
    int16_t speed_max;            // highest wheel speed
} follow_gains_t;

typedef struct {
    int16_t last_x;               // last position where the line was seen
    int16_t history[FOLLOW_D_WINDOW]; // last errors, oldest at [next] (for D)
    uint8_t next;                 // index of the oldest error in history
    int32_t integral;             // running sum of the error (for I)
    uint8_t started;              // 0 until the first step
} follow_state_t;

// Clear the state before each run.
void follow_reset(follow_state_t *st);

// One control step. found/x come from line_position(). Writes the wheel
// speeds to *left and *right.
void follow_step(const follow_gains_t *g, follow_state_t *st,
                 uint8_t found, int16_t x, int16_t *left, int16_t *right);

#endif // FOLLOW_H
