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
//   2. drive_inch()    Drive straight for inch_ms so the wheels end up on
//                      the intersection. DN1/DN5 passing over the cross
//                      line show a left/right branch; DN2-DN4 still on black
//                      at the end show the line goes on straight; all five
//                      on black is the finish area.
//   3. drive_turn()    Spin until DN3 has left the current line and found
//                      the next one.

#ifndef DRIVE_H
#define DRIVE_H

#include <stdint.h>
#include "follow.h"
#include "line.h"
#include "maze.h"

// Darkness (0-1000) at or above this counts as "on the line"
#define DRIVE_DARK         600

// Darkness below this counts as "off the line" (lower than DRIVE_DARK so a
// sensor on the edge of the line can't flicker between the two)
#define DRIVE_LIGHT        300

// Readings in a row needed to report a branch or a dead end, so one noisy
// reading can't stop the robot
#define DRIVE_CONFIRM      2

typedef struct {
    int16_t  inch_speed;      // PWM duty for driving onto an intersection
    uint16_t inch_ms;         // how long, from DN1/DN5 to the wheels
    int16_t  turn_speed;      // PWM duty of each wheel while spinning
    uint16_t turn_timeout_ms; // give up on a turn after this long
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
// motors at the end.
void drive_inch(const drive_config_t *c, const line_cal_t *cal,
                maze_options_t *o);

// Turn in place: MAZE_LEFT, MAZE_RIGHT or MAZE_BACK (MAZE_STRAIGHT does
// nothing). o is what drive_inch() found here, so a U-turn knows how many
// lines to spin past. Returns 0 if a line wasn't found within
// turn_timeout_ms.
uint8_t drive_turn(const drive_config_t *c, const line_cal_t *cal, char turn,
                   const maze_options_t *o);

#endif // DRIVE_H
