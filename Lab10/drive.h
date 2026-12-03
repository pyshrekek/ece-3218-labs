#ifndef DRIVE_H
#define DRIVE_H

#include <stdint.h>
#include "follow.h"
#include "line.h"
#include "maze.h"

// Darkness (0-1000) at or above this counts as on the line
#define DRIVE_DARK         600

// Percent of drive_inch() all five sensors must be dark for the STOP dot
#define DRIVE_FINISH_PERCENT  50

// Turns slow down this many degrees before the target angle
#define DRIVE_SLOW_DEG  30

// Readings in a row needed to report a branch or a dead end
#define DRIVE_CONFIRM      2

typedef struct {
    int16_t  inch_speed;      // PWM duty for driving onto an intersection
    uint16_t inch_counts;     // encoder counts from DN1/DN5 to the wheels
    int16_t  turn_speed;      // PWM duty of each wheel while spinning
    int16_t  turn_slow_speed; // ...near the target angle
    uint16_t turn_90_counts;  // encoder counts of each wheel for 90 degrees
    uint16_t timeout_ms;      // give up on an inch or turn after this long
    uint16_t settle_ms;       // pause after braking, before looking or turning
    uint16_t holdoff_ms;      // ignore branches for this long after starting
} drive_config_t;

typedef enum {
    DRIVE_BRANCH,     // DN1 or DN5 sees a line (or the finish area)
    DRIVE_DEAD_END,   // the line ended
    DRIVE_STOPPED     // button A was pressed
} drive_event_t;

// Follow the line until a branch, a dead end or button A
drive_event_t drive_follow(const drive_config_t *c, const follow_gains_t *g,
                           const line_cal_t *cal);

// Drive onto the intersection and find the open ways, returns 0 if stuck
uint8_t drive_inch(const drive_config_t *c, const line_cal_t *cal,
                   maze_options_t *o);

// Turn in place, returns 0 if no line was found near the target angle
uint8_t drive_turn(const drive_config_t *c, const line_cal_t *cal, char turn);

#endif
