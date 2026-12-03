#include <stdlib.h>
#include "drive.h"
#include "button.h"
#include "encoders.h"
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

        // The side sensors can still be over the old cross line after a turn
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

// Brake and wait settle_ms so the robot has stopped
static void brake_and_settle(const drive_config_t *c, const line_cal_t *cal)
{
    motors_brake();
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

// Average distance of both wheels since encoders_reset(), in counts
static uint16_t wheel_travel(void)
{
    int16_t left, right;

    encoders_read(&left, &right);
    return (uint16_t)((abs(left) + abs(right)) / 2);
}

uint8_t drive_inch(const drive_config_t *c, const line_cal_t *cal,
                   maze_options_t *o)
{
    uint16_t travel = 0, all_dark_travel = 0;

    o->left = o->right = 0;

    encoders_reset();
    motors_set_speed(c->inch_speed, c->inch_speed);
    stopwatch_start(cal);

    while (travel < c->inch_counts) {
        if (past_ms(c->timeout_ms)) {
            motors_brake();
            return 0;
        }

        // DN1/DN5 cross the side branches during the first part of this
        if (dark[DN1] >= DRIVE_DARK) o->left  = 1;
        if (dark[DN5] >= DRIVE_DARK) o->right = 1;

        uint8_t was_all_dark = all_dark();
        uint16_t before = travel;
        read_dark(cal);
        travel = wheel_travel();
        if (was_all_dark)
            all_dark_travel += travel - before;
    }

    brake_and_settle(c, cal);

    // The front sensors are past the intersection, so a line means straight
    o->straight = dark[DN2] >= DRIVE_DARK || dark[DN3] >= DRIVE_DARK ||
                  dark[DN4] >= DRIVE_DARK;

    // A tee covers all five for a few mm, the STOP dot for most of the drive
    o->finish = (uint32_t)all_dark_travel * 100 >=
                (uint32_t)c->inch_counts * DRIVE_FINISH_PERCENT;
    return 1;
}

// Spin counterclockwise (dir = -1) or clockwise (dir = 1)
static void spin(int8_t dir, int16_t speed)
{
    motors_set_speed(dir * speed, -dir * speed);
}

uint8_t drive_turn(const drive_config_t *c, const line_cal_t *cal, char turn)
{
    if (turn == MAZE_STRAIGHT)
        return 1;

    // Left spins counterclockwise; right and U-turn spin clockwise
    int8_t dir = turn == MAZE_LEFT ? -1 : 1;

    // Stop at the first line within 45 degrees of the target angle
    uint16_t quarter = c->turn_90_counts;
    uint16_t target  = turn == MAZE_UTURN ? 2 * quarter : quarter;
    uint16_t first   = target - quarter / 2;                // -45 degrees
    uint16_t last    = target + quarter / 2;                // +45 degrees
    uint16_t slow_at = target - quarter * DRIVE_SLOW_DEG / 90;

    encoders_reset();
    spin(dir, c->turn_speed);
    stopwatch_start(cal);

    uint8_t ok;
    for (;;) {
        uint16_t turned = wheel_travel();

        if (turned >= first && dark[DN3] >= DRIVE_DARK) {
            ok = 1;
            break;
        }
        if (turned > last || past_ms(c->timeout_ms)) {
            ok = 0;
            break;
        }

        // Slow down near the target so DN3 stops on the line
        if (turned >= slow_at)
            spin(dir, c->turn_slow_speed);

        read_dark(cal);
    }

    brake_and_settle(c, cal);
    return ok;
}
