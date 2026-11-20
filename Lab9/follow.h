#ifndef FOLLOW_H
#define FOLLOW_H

#include <stdint.h>

// Gains are divided by this, so KP = 32 means 0.5 PWM step per 0.1 mm
#define FOLLOW_GAIN_DIV  64

// Error used when the line is lost, on the side it was last seen
#define FOLLOW_LOST_X    300

// Limit on the integral sum to stop wind-up
#define FOLLOW_I_LIMIT   20000

// Loops the D term looks back over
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

void follow_reset(follow_state_t *st);

// One control step, found and x come from line_position()
void follow_step(const follow_gains_t *g, follow_state_t *st,
                 uint8_t found, int16_t x, int16_t *left, int16_t *right);

#endif
