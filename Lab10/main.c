#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>
#include "OLED.h"
#include "button.h"
#include "drive.h"
#include "follow.h"
#include "line.h"
#include "maze.h"
#include "motors.h"
#include "sensors.h"

// Lab 9's PID, slower since the robot stops at every intersection
#define EXPLORE_BASE  40    // base PWM duty while exploring
#define RUN_BASE      40    // base PWM duty on the solved run (try raising)
#define KP            70    // P gain / FOLLOW_GAIN_DIV (64)
#define KI            0     // I gain / FOLLOW_GAIN_DIV
#define KD            520   // D gain / FOLLOW_GAIN_DIV
#define SPEED_MIN     -50   // inner wheel limit
#define SPEED_MAX     160   // outer wheel limit

// Each wheel stays within STEER_LIMIT of the base (after a turn, once
// HOLDOFF_MS is up). The maze lines are straight, so this is plenty to stay
// on them, but it stops the robot from swinging around a corner before
// DN1/DN5 reach the side line.
#define STEER_LIMIT   12

// All five sensors dark this long while crossing is the STOP dot
#define FINISH_MS     100

// Turning in place: TURN_90_MS is how long a 90 degree spin takes at
// TURN_SPEED. Lines are ignored until 45 degrees before the target, then
// the robot slows to TURN_SLOW_SPEED and stops on the line.
#define TURN_SPEED       60
#define TURN_SLOW_SPEED  40
#define TURN_90_MS       250

// Stop if a turn takes longer than this (robot stuck or lifted)
#define MOVE_TIMEOUT_MS  2000

// Stand still this long after braking, before looking or moving on
#define SETTLE_MS     250

// Ignore branches this long after a stop, and after a turn steer with the
// full range this long
#define HOLDOFF_MS    150

// 1 = left-hand rule, 0 = right-hand rule
#define LEFT_HAND     1

// Calibration spin: right, left twice as long, right, at CAL_SPEED
#define CAL_SPEED     50
#define CAL_SPIN_MS   300

// 31.4 kHz, the smoothest and quietest prescaler in Lab 7
#define PWM_PRESCALE  PRESCALE_1

static const follow_gains_t explore_gains = {
    .kp = KP, .ki = KI, .kd = KD,
    .base_left = EXPLORE_BASE, .base_right = EXPLORE_BASE,
    .speed_min = SPEED_MIN, .speed_max = SPEED_MAX,
};

static const follow_gains_t run_gains = {
    .kp = KP, .ki = KI, .kd = KD,
    .base_left = RUN_BASE, .base_right = RUN_BASE,
    .speed_min = SPEED_MIN, .speed_max = SPEED_MAX,
};

static const drive_config_t drive = {
    .steer_limit = STEER_LIMIT, .finish_ms = FINISH_MS,
    .turn_speed = TURN_SPEED, .turn_slow_speed = TURN_SLOW_SPEED,
    .turn_90_ms = TURN_90_MS,
    .timeout_ms = MOVE_TIMEOUT_MS, .settle_ms = SETTLE_MS,
    .holdoff_ms = HOLDOFF_MS,
};

static line_cal_t cal;
static maze_path_t path;
static uint16_t sensor_values[SENSOR_COUNT];
static char text[OLED_TEXT_MAX + 1];
static char message[OLED_TEXT_MAX + 1];   // for error_screen()
static char choice[OLED_TEXT_MAX + 1];    // last show_choice() text

static void line_text(uint8_t line, const char *s)
{
    snprintf(text, sizeof text, "%s", s);
    OLED_writeTextLine(line, text);
}

static void delay_ms(uint16_t ms)
{
    while (ms--)
        _delay_ms(1);
}

// The path on lines 3-6, 16 turns per line
static void show_path(void)
{
    snprintf(text, sizeof text, "Path (%u turns)", path.length);
    OLED_writeTextLine(2, text);
    for (uint8_t i = 0; i < 4; i++) {
        uint8_t start = i * OLED_TEXT_MAX;
        line_text(3 + i, start < path.length ? path.turns + start : "");
    }
}

// Show the ways open at the last stop, the turn taken and how long the
// robot rolled over the cross line on line 0, e.g. "L-R > L  140ms"
static void show_choice(const maze_options_t *o, char turn)
{
    snprintf(choice, sizeof choice, "%c%c%c > %c  %ums",
             o->left ? 'L' : '-', o->straight ? 'S' : '-',
             o->right ? 'R' : '-', turn, drive_cross_ms());
    line_text(0, choice);
}

// Show a problem on line 1 and wait for A, line 0 keeps the last choice
static void error_screen(const char *what)
{
    motors_brake();
    line_text(1, what);
    line_text(7, "A = back");
    button_a_wait();
}

// Spin for ms milliseconds while calibrating
static void spin_and_calibrate(int16_t left, int16_t right, uint16_t ms)
{
    uint32_t elapsed_us = 0;

    motors_set_speed(left, right);
    sensors_read(sensor_values);        // starts the stopwatch
    line_cal_update(&cal, sensor_values);

    while (elapsed_us < (uint32_t)ms * 1000) {
        elapsed_us += sensors_elapsed_us();
        sensors_read(sensor_values);
        line_cal_update(&cal, sensor_values);
    }
}

// Spin over the line until every sensor has seen white and black
static void calibrate(void)
{
    for (;;) {
        OLED_clearDisplayRam();
        line_text(0, "Put on start");
        line_text(7, "A = calibrate");
        button_a_wait();
        line_text(7, "Calibrating...");
        delay_ms(300);

        line_cal_reset(&cal);
        spin_and_calibrate( CAL_SPEED, -CAL_SPEED, CAL_SPIN_MS);
        spin_and_calibrate(-CAL_SPEED,  CAL_SPEED, 2 * CAL_SPIN_MS);
        spin_and_calibrate( CAL_SPEED, -CAL_SPEED, CAL_SPIN_MS);
        motors_brake();

        int8_t bad = line_cal_check(&cal);
        if (bad < 0)
            return;

        snprintf(text, sizeof text, "DN%d not swept", bad + 1);
        OLED_writeTextLine(2, text);
        line_text(3, "A = try again");
        button_a_wait();
    }
}

// Wait for A with a title on the top line
static void wait_to_start(const char *title, const char *prompt)
{
    OLED_clearDisplayRam();
    line_text(0, title);
    line_text(1, choice);               // the last stop of the last run
    if (path.length > 0)
        show_path();
    line_text(7, prompt);
    button_a_wait();
    line_text(7, "A = stop");
    delay_ms(500);                      // time to get your hand clear
}

// Explore until the finish, returns 1 if it was found
static uint8_t explore(void)
{
    maze_options_t o;

    maze_path_reset(&path);
    wait_to_start("Explore", "A = explore");

    for (;;) {
        if (drive_follow(&drive, &explore_gains, &cal, &o) == DRIVE_STOPPED)
            return 0;
        drive_stop(&drive, &cal);       // look at every intersection

        if (o.finish)
            return 1;

        // Every stop is saved, plain corners too, so the solved run never
        // has to tell a corner from a decision
        char turn = maze_choose(&o, LEFT_HAND);
        show_choice(&o, turn);
        if (!maze_path_add(&path, turn)) {
            error_screen("Path too long");
            return 0;
        }
        show_path();

        if (!drive_turn(&drive, &cal, turn)) {
            error_screen("Turn missed line");
            return 0;
        }
    }
}

// Drive the solved path from the start to the finish
static void run(void)
{
    maze_options_t o;
    uint8_t next = 0;                   // index of the next turn

    wait_to_start("Solved", "A = run path");

    for (;;) {
        if (next < path.length)
            snprintf(text, sizeof text, "Step %u of %u", next + 1,
                     path.length);
        else
            snprintf(text, sizeof text, "To finish");
        OLED_writeTextLine(1, text);

        // Straight through an intersection without stopping, drive_turn()
        // stops for the others
        if (drive_follow(&drive, &run_gains, &cal, &o) == DRIVE_STOPPED)
            return;

        if (o.finish) {
            if (next < path.length) {
                snprintf(message, sizeof message, "Finish early %u",
                         next + 1);
                error_screen(message);
            }
            return;
        }

        if (next >= path.length) {
            show_choice(&o, '?');
            error_screen("Missed finish");
            return;
        }

        // DN1/DN5 read the sides well, but straight is one reading of
        // DN2-DN4, so S is taken without checking it
        char turn = path.turns[next++];
        show_choice(&o, turn);
        if (turn != MAZE_STRAIGHT && !maze_turn_open(&o, turn)) {
            snprintf(message, sizeof message, "Step %u: no %c", next, turn);
            error_screen(message);
            return;
        }

        if (!drive_turn(&drive, &cal, turn)) {
            error_screen("Turn missed line");
            return;
        }
    }
}

int main(void)
{
    motors_init();
    motors_pwm_init(PWM_PRESCALE, 0);
    sensors_init();
    button_a_init();
    OLED_init();
    OLED_reset();
    OLED_clearDisplayRam();
    OLED_configureDefault();

    calibrate();
    while (!explore())
        ;
    for (;;)
        run();
}
