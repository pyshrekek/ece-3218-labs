#ifndef DRIVE_H
#define DRIVE_H

#include <stdint.h>
#include "follow.h"
#include "line.h"
#include "maze.h"

// Darkness (0-1000) at or above this counts as on the line
#define DRIVE_DARK         600

// Readings in a row needed to report a branch or a dead end
#define DRIVE_CONFIRM      2

typedef struct {
    int16_t  steer_limit;     // most each wheel strays from the base speed
    uint16_t finish_ms;       // all five dark this long is the STOP dot
    int16_t  turn_speed;      // PWM duty of each wheel while spinning
    int16_t  turn_slow_speed; // ...once the line can be the right one
    uint16_t turn_90_ms;      // about how long a 90 degree spin takes
    uint16_t timeout_ms;      // give up on a turn after this long
    uint16_t settle_ms;       // pause after braking, before looking
    uint16_t holdoff_ms;      // no branches (or steer limit after a turn)
} drive_config_t;

typedef enum {
    DRIVE_ARRIVED,    // stopped at an intersection, dead end or the finish
    DRIVE_STOPPED     // button A was pressed
} drive_event_t;

// Follow the line to the next intersection or dead end and fill in the
// open ways. Past a cross line the robot is left rolling straight.
drive_event_t drive_follow(const drive_config_t *c, const follow_gains_t *g,
                           const line_cal_t *cal, maze_options_t *o);

// Brake and pause if drive_follow() left the robot rolling
void drive_stop(const drive_config_t *c, const line_cal_t *cal);

// How long the last stop rolled over the cross line, 0 at a dead end
uint16_t drive_cross_ms(void);

// Stop and turn in place (S keeps rolling), returns 0 if no line was found
// near the target angle
uint8_t drive_turn(const drive_config_t *c, const line_cal_t *cal, char turn);

#endif
