#ifndef LINE_H
#define LINE_H

#include <stdint.h>
#include "sensors.h"

// Sensor positions from the center in tenths of a mm, left is negative
#define LINE_SENSOR_X_TENTHS_MM  { -300, -100, 0, 100, 300 }

// Smallest white to black change (ticks) that counts as calibrated
#define LINE_CAL_MIN_RANGE  500

// Darkness of a fully black sensor
#define LINE_DARK_MAX  1000

// Below this total darkness there is no line under the sensors
#define LINE_MIN_TOTAL  300

typedef struct {
    uint16_t min[SENSOR_COUNT];    // whitest time seen (ticks)
    uint16_t max[SENSOR_COUNT];    // darkest time seen (ticks)
} line_cal_t;

void line_cal_reset(line_cal_t *cal);

// Widen each sensor's min/max with one reading
void line_cal_update(line_cal_t *cal, const uint16_t values[SENSOR_COUNT]);

// First sensor that never saw both white and black, or -1 if none
int8_t line_cal_check(const line_cal_t *cal);

// Darkness of each sensor: 0 on white, LINE_DARK_MAX on black
void line_normalize(const line_cal_t *cal, const uint16_t values[SENSOR_COUNT],
                    uint16_t dark[SENSOR_COUNT]);

// Line position in tenths of a mm, returns 0 if there is no line
uint8_t line_position(const uint16_t dark[SENSOR_COUNT], int16_t *x);

#endif
