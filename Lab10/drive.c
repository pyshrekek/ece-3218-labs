#include "drive.h"
#include "button.h"
#include "motors.h"
#include "sensors.h"

#define DN1  0
#define DN2  1
#define DN3  2
#define DN4  3
#define DN5  4

static uint16_t raw[SENSOR_COUNT];
static uint16_t dark[SENSOR_COUNT];

// Time since stopwatch_start(), added up over sensor readings with the
// sensor stopwatch (each reading takes a different time).
static uint32_t elapsed_us;

static void read_dark(const line_cal_t *cal)
{
    elapsed_us += sensors_elapsed_us();
    sensors_read(raw);
    line_normalize(cal, raw, dark);
}

static void stopwatch_start(const line_cal_t *cal)
{
    sensors_read(raw);                 // restarts the sensor stopwatch
    line_normalize(cal, raw, dark);
    elapsed_us = 0;
}

static uint8_t past_ms(uint16_t ms)
{
    return elapsed_us >= (uint32_t)ms * 1000;
}

drive_event_t drive_follow(const drive_config_t *c, const follow_gains_t *g,
                           const line_cal_t *cal)
{
    follow_state_t st;
    uint8_t branch = 0, lost = 0;
    int16_t x = 0, left, right;

    follow_reset(&st);
    stopwatch_start(cal);

    for (;;) {
        if (button_a_pressed()) {
            motors_brake();
            button_a_wait_release();
            return DRIVE_STOPPED;
        }

        read_dark(cal);
        uint8_t found = line_position(dark, &x);

        // Right after a turn the side sensors can still be over the old
        // cross line, so don't look for branches until holdoff_ms
        if (past_ms(c->holdoff_ms) &&
            (dark[DN1] >= DRIVE_DARK || dark[DN5] >= DRIVE_DARK))
            branch++;
        else
            branch = 0;
        lost = found ? 0 : lost + 1;

        if (branch >= DRIVE_CONFIRM)
            return DRIVE_BRANCH;
        if (lost >= DRIVE_CONFIRM)
            return DRIVE_DEAD_END;

        follow_step(g, &st, found, x, &left, &right);
        motors_set_speed(left, right);
    }
}

void drive_inch(const drive_config_t *c, const line_cal_t *cal,
                maze_options_t *o)
{
    o->left = o->right = 0;

    motors_set_speed(c->inch_speed, c->inch_speed);
    stopwatch_start(cal);

    do {
        // DN1/DN5 cross the side branches during the first part of this
        if (dark[DN1] >= DRIVE_DARK) o->left  = 1;
        if (dark[DN5] >= DRIVE_DARK) o->right = 1;
        read_dark(cal);
    } while (!past_ms(c->inch_ms));

    motors_brake();

    // The wheels are on the intersection, so the front sensors are past
    // it: anything they see is the line going on straight
    o->straight = dark[DN2] >= DRIVE_DARK || dark[DN3] >= DRIVE_DARK ||
                  dark[DN4] >= DRIVE_DARK;
    o->finish = 1;
    for (uint8_t i = 0; i < SENSOR_COUNT; i++)
        if (dark[i] < DRIVE_DARK)
            o->finish = 0;
}

// Keep reading until DN3 is on a line (on = 1) or off it (on = 0).
// Returns 0 if turn_timeout_ms runs out first.
static uint8_t wait_dn3(const drive_config_t *c, const line_cal_t *cal,
                        uint8_t on)
{
    while (on ? dark[DN3] < DRIVE_DARK : dark[DN3] >= DRIVE_LIGHT) {
        if (past_ms(c->turn_timeout_ms))
            return 0;
        read_dark(cal);
    }
    return 1;
}

uint8_t drive_turn(const drive_config_t *c, const line_cal_t *cal, char turn,
                   const maze_options_t *o)
{
    int16_t s = c->turn_speed;

    if (turn == MAZE_STRAIGHT)
        return 1;

    // Left spins counterclockwise; right and back spin clockwise
    if (turn == MAZE_LEFT)
        motors_set_speed(-s, s);
    else
        motors_set_speed(s, -s);
    stopwatch_start(cal);

    // Leave the line DN3 is on now (if any), then count lines until the
    // one we want. A U-turn spins past the right branch first, if there is
    // one, to reach the line the robot came in on.
    uint8_t lines = (turn == MAZE_BACK && o->right) ? 2 : 1;
    uint8_t ok = wait_dn3(c, cal, 0);
    while (ok && lines--)
        ok = wait_dn3(c, cal, 1) && (lines == 0 || wait_dn3(c, cal, 0));

    motors_brake();
    return ok;
}
