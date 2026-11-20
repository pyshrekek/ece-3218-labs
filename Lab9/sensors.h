//   index  name          pin
//     0    DN1 (left)    PD6
//     1    DN2           PF7
//     2    DN3 (center)  PF5
//     3    DN4           PF4
//     4    DN5 (right)   PF1

#ifndef SENSORS_H
#define SENSORS_H

#include <stdint.h>

#define SENSOR_COUNT         5
#define SENSOR_TICKS_PER_US  2

// Sensors still high after this many ticks (4 ms) read as exactly this value.
#define SENSOR_TIMEOUT       8000u

void sensors_init(void);

// Read all five sensors at once
void sensors_read(uint16_t values[SENSOR_COUNT]);

// Microseconds since the last sensors_read() started timing
uint16_t sensors_elapsed_us(void);

#endif
