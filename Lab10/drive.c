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

// Time since stopwatch_start(), added up over sensor readings
static uint32_t elapsed_us;

// How long the last cross() rolled, 0 after a dead end
static uint16_t cross_ms;

// 1 while cross() has left the robot rolling straight
static uint8_t rolling;

// 1 after drive_turn() spun, until drive_follow() has straightened out
static uint8_t turned;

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

// Brake and wait settle_ms so the robot has stopped
static void brake_and_settle(const drive_config_t *c, const line_cal_t *cal)
{
    motors_brake();
    rolling = 0;
    stopwatch_start(cal);
    while (!past_ms(c->settle_ms))
        read_dark(cal);
}

static uint8_t all_dark(void)
{
    for (uint8_t i = 0; i < SENSOR_COUNT; i++)
        if (dark[i] < DRIVE_DARK)
            return 0;
    return 1;
}

static int16_t clamp16(int16_t v, int16_t lo, int16_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static uint8_t stop_pressed(void)
{
    if (!button_a_pressed())
        return 0;
    motors_brake();
    rolling = 0;
    button_a_wait_release();
    return 1;
}

// Roll straight over the cross line until DN1 and DN5 are past it, noting
// which sides have a branch. Stops only on the STOP dot.
static drive_event_t cross(const drive_config_t *c, const follow_gains_t *g,
                           const line_cal_t *cal, maze_options_t *o)
{
    uint32_t light_us = 0;              // last time not all five were dark
    uint8_t clear = 0;

    motors_set_speed(g->base_left, g->base_right);
    stopwatch_start(cal);

    for (;;) {
        if (stop_pressed())
            return DRIVE_STOPPED;

        uint8_t left  = dark[DN1] >= DRIVE_DARK;
        uint8_t right = dark[DN5] >= DRIVE_DARK;
        if (left)  o->left  = 1;
        if (right) o->right = 1;

        clear = left || right ? 0 : clear + 1;
        if (clear >= DRIVE_CONFIRM)
            break;

        // A cross line covers all five for a few mm, the STOP dot for longer
        if (!all_dark())
            light_us = elapsed_us;
        else if (elapsed_us - light_us >= (uint32_t)c->finish_ms * 1000) {
            o->finish = 1;
            break;
        }

        read_dark(cal);
    }

    cross_ms = elapsed_us / 1000;

    if (o->finish) {
        brake_and_settle(c, cal);
        return DRIVE_ARRIVED;
    }

    // DN2-DN4 are ahead of DN1/DN5, past the cross line, so a line there
    // means straight is open
    o->straight = dark[DN2] >= DRIVE_DARK || dark[DN3] >= DRIVE_DARK ||
                  dark[DN4] >= DRIVE_DARK;
    rolling = 1;
    return DRIVE_ARRIVED;
}

drive_event_t drive_follow(const drive_config_t *c, const follow_gains_t *g,
                           const line_cal_t *cal, maze_options_t *o)
{
    follow_state_t st;
    uint8_t branch = 0, lost = 0;
    int16_t x = 0, left, right;

    // Only a spin leaves the robot at an angle to the line, going straight
    // keeps the steer limit from the start
    uint8_t merge = turned;

    o->left = o->straight = o->right = o->finish = 0;
    rolling = 0;                        // following takes over the motors
    turned = 0;
    follow_reset(&st);
    stopwatch_start(cal);

    for (;;) {
        if (stop_pressed())
            return DRIVE_STOPPED;

        read_dark(cal);

        // Steer on DN2-DN4 only, so a side line reaching DN1/DN5 doesn't
        // pull the robot toward it before the branch is reported
        uint16_t center[SENSOR_COUNT] = {
            0, dark[DN2], dark[DN3], dark[DN4], 0
        };
        uint8_t found = line_position(center, &x);

        // The line has ended only when no sensor sees it
        int16_t any_x;
        uint8_t any = line_position(dark, &any_x);

        // The side sensors can still be over the old cross line after a turn
        uint8_t settled = past_ms(c->holdoff_ms);
        if (settled && (dark[DN1] >= DRIVE_DARK || dark[DN5] >= DRIVE_DARK))
            branch++;
        else
            branch = 0;
        lost = any ? 0 : lost + 1;

        if (branch >= DRIVE_CONFIRM)
            return cross(c, g, cal, o);
        if (lost >= DRIVE_CONFIRM) {    // dead end: nothing is open
            cross_ms = 0;
            brake_and_settle(c, cal);
            return DRIVE_ARRIVED;
        }

        follow_step(g, &st, found, x, &left, &right);

        // After a turn the full range straightens the robot out on the new
        // line. Otherwise each wheel stays near the base, so a corner is
        // driven into, not swung around before DN1/DN5 reach it.
        if (settled || !merge) {
            left  = clamp16(left,  g->base_left  - c->steer_limit,
                            g->base_left  + c->steer_limit);
            right = clamp16(right, g->base_right - c->steer_limit,
                            g->base_right + c->steer_limit);
        }
        motors_set_speed(left, right);
    }
}

// Spin counterclockwise (dir = -1) or clockwise (dir = 1)
static void spin(int8_t dir, int16_t speed)
{
    motors_set_speed(dir * speed, -dir * speed);
}

void drive_stop(const drive_config_t *c, const line_cal_t *cal)
{
    if (rolling)
        brake_and_settle(c, cal);
}

uint16_t drive_cross_ms(void)
{
    return cross_ms;
}

uint8_t drive_turn(const drive_config_t *c, const line_cal_t *cal, char turn)
{
    if (turn == MAZE_STRAIGHT)
        return 1;

    drive_stop(c, cal);

    // Left spins counterclockwise; right and U-turn spin clockwise
    int8_t dir = turn == MAZE_LEFT ? -1 : 1;

    // Ignore lines until about 45 degrees before the target. That skips the
    // line the robot is on and, for a U-turn, the right branch.
    uint16_t ignore_ms = turn == MAZE_UTURN ? c->turn_90_ms * 3 / 2
                                            : c->turn_90_ms / 2;

    spin(dir, c->turn_speed);
    stopwatch_start(cal);

    uint8_t ok;
    for (;;) {
        // Spinning clockwise the line reaches DN4 first, so it is centered
        // under DN3 once DN2 is as dark as DN4 (mirrored counterclockwise)
        uint8_t centered = dark[DN3] >= DRIVE_DARK &&
            (dir > 0 ? dark[DN2] >= dark[DN4] : dark[DN4] >= dark[DN2]);

        if (past_ms(ignore_ms)) {
            if (centered) {
                ok = 1;
                break;
            }
            // Slow down so DN3 stops on the line
            spin(dir, c->turn_slow_speed);
        }
        if (past_ms(c->timeout_ms)) {
            ok = 0;
            break;
        }

        read_dark(cal);
    }

    brake_and_settle(c, cal);
    turned = 1;
    return ok;
}
