// Robot moves for the maze: follow a line to the next intersection, drive
// onto it while checking which ways are open, and turn in place.
//
// Where the sensors are matters here (see line.h): DN2-DN4 are in front,
// and DN1/DN5 sit 30 mm out to the sides and about 12 mm behind them. The
// wheels are further back still, so the robot has to drive forward a bit
// after seeing an intersection before it can turn on the spot.
//
//   1. drive_follow()  Follow the line (Lab 9 PID) until DN1 or DN5 sees a
//                      branch, or every sensor sees white (dead end).
//   2. drive_inch()    Drive straight inch_counts encoder counts so the
//                      wheels end up on the intersection. DN1/DN5 passing
//                      over the cross line show a left/right branch;
//                      DN2-DN4 still on black at the end show the line goes
//                      on straight; all five on black for most of the drive
//                      is the STOP dot.
//   3. drive_turn()    Spin, measuring the angle with the encoders, and
//                      stop when DN3 finds a line within 45 degrees of 90
//                      (left/right) or 180 (U-turn), slowing down near it.

#ifndef DRIVE_H
#define DRIVE_H

#include <stdint.h>
#include "follow.h"
#include "line.h"
#include "maze.h"

// Darkness (0-1000) at or above this counts as "on the line"
#define DRIVE_DARK         600

// All five sensors must be on black for at least this much of drive_inch()
// to count as the STOP dot. Crossing a tee or 4-way line only covers all
// five for the few mm where DN2-DN4 and DN1/DN5 are both on it.
#define DRIVE_FINISH_PERCENT  50

// Turns slow down this many degrees before the target angle
#define DRIVE_SLOW_DEG  30

// Readings in a row needed to report a branch or a dead end, so one noisy
// reading can't stop the robot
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

// Follow the line until something happens. Leaves the motors running
// (except after DRIVE_STOPPED) so drive_inch() carries on smoothly.
drive_event_t drive_follow(const drive_config_t *c, const follow_gains_t *g,
                           const line_cal_t *cal);

// Drive onto the intersection and report which ways are open. Stops the
// motors at the end. Returns 0 if the wheels didn't get there within
// timeout_ms (robot stuck).
uint8_t drive_inch(const drive_config_t *c, const line_cal_t *cal,
                   maze_options_t *o);

// Turn in place: MAZE_LEFT, MAZE_RIGHT or MAZE_UTURN (MAZE_STRAIGHT does
// nothing). Returns 0 if no line was found near the target angle or within
// timeout_ms.
uint8_t drive_turn(const drive_config_t *c, const line_cal_t *cal, char turn);

#endif // DRIVE_H
