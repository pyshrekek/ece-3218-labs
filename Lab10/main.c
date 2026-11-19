// ECE 3218 Lab 10: Maze solving with the Pololu 3pi+ robot
//
// The maze is black lines on white with square (90 degree) turns and
// intersections, dead ends, and a black finish area wider than the sensors.
//
//   1. Put the robot on the start line and press A. It spins over the line
//      to calibrate the sensors (same as Lab 9).
//   2. Press A to explore. The robot uses the left-hand rule at every
//      intersection, recording each turn (maze.h) and cutting out the dead
//      ends as it goes, until it reaches the finish.
//   3. Put it back on the start and press A to drive the solved path
//      without any dead ends. Press A again after it finishes to repeat.
//
// Press A while it is driving to stop. Press RESET to explore again.
//
// All tuning values are the #defines below.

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

// ---- Tuning ------------------------------------------------------------------

// Line following between intersections: Lab 9's PID, slower, because the
// robot has to stop at every intersection
#define EXPLORE_BASE  70    // base PWM duty while exploring
#define RUN_BASE      70    // base PWM duty on the solved run (try raising)
#define KP            70    // P gain / FOLLOW_GAIN_DIV (64)
#define KI            0     // I gain / FOLLOW_GAIN_DIV
#define KD            520   // D gain / FOLLOW_GAIN_DIV
#define SPEED_MIN     -50   // inner wheel limit
#define SPEED_MAX     160   // outer wheel limit

// Driving onto an intersection. Tune INCH_MS so that when the robot stops
// at an intersection, the wheels are on the cross line.
#define INCH_SPEED    60
#define INCH_MS       120

// Turning in place
#define TURN_SPEED       70
#define TURN_TIMEOUT_MS  2000   // stop if no line is found (robot lifted)

// Ignore branches this long after leaving an intersection
#define HOLDOFF_MS    150

// 1 = left-hand rule, 0 = right-hand rule
#define LEFT_HAND     1

// Calibration spin: right, left twice as long, right, at CAL_SPEED
#define CAL_SPEED     50
#define CAL_SPIN_MS   300

// Lab 7 found N = 1 (31.4 kHz) the smoothest and quietest PWM prescaler
#define PWM_PRESCALE  PRESCALE_1

// -----------------------------------------------------------------------------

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
    .inch_speed = INCH_SPEED, .inch_ms = INCH_MS,
    .turn_speed = TURN_SPEED, .turn_timeout_ms = TURN_TIMEOUT_MS,
    .holdoff_ms = HOLDOFF_MS,
};

static line_cal_t cal;
static maze_path_t path;
static uint16_t sensor_values[SENSOR_COUNT];
static char text[OLED_TEXT_MAX + 1];
static char message[OLED_TEXT_MAX + 1];   // for error_screen()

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

// Show a problem and wait for A
static void error_screen(const char *what)
{
    motors_brake();
    line_text(0, "Problem:");
    line_text(1, what);
    line_text(7, "A = back");
    button_a_wait();
}

// ---- Calibration (Lab 9) ------------------------------------------------------

// Spin at (left, right) for ms milliseconds, calibrating the whole time.
// Uses the sensor stopwatch, since each reading takes a different time.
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

// Spin over the line until every sensor has seen white and black. The spin
// is left-right-left symmetric, so the robot ends up facing the line again.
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

// ---- Explore and run --------------------------------------------------------

// Wait for A with a title on the top line
static void wait_to_start(const char *title, const char *prompt)
{
    OLED_clearDisplayRam();
    line_text(0, title);
    if (path.length > 0)
        show_path();
    line_text(7, prompt);
    button_a_wait();
    line_text(7, "A = stop");
    delay_ms(500);                      // time to get your hand clear
}

// Explore with the wall-follower rule until the finish. Returns 1 if the
// finish was found.
static uint8_t explore(void)
{
    maze_options_t o;

    maze_path_reset(&path);
    wait_to_start("Explore", "A = explore");

    for (;;) {
        if (drive_follow(&drive, &explore_gains, &cal) == DRIVE_STOPPED)
            return 0;

        drive_inch(&drive, &cal, &o);
        if (o.finish)
            return 1;

        char turn = maze_choose(&o, LEFT_HAND);
        if (!maze_path_add(&path, turn)) {
            error_screen("Path too long");
            return 0;
        }
        show_path();

        if (!drive_turn(&drive, &cal, turn, &o)) {
            error_screen("No line in turn");
            return 0;
        }
    }
}

// Drive the solved path from the start to the finish.
static void run(void)
{
    maze_options_t o;

    wait_to_start("Solved", "A = run path");

    for (uint8_t i = 0; ; i++) {
        if (i < path.length)
            snprintf(text, sizeof text, "Step %u of %u", i + 1, path.length);
        else
            snprintf(text, sizeof text, "To finish");
        OLED_writeTextLine(1, text);

        if (drive_follow(&drive, &run_gains, &cal) == DRIVE_STOPPED)
            return;

        drive_inch(&drive, &cal, &o);
        if (o.finish) {
            if (i < path.length) {
                snprintf(message, sizeof message, "Finish early %u", i + 1);
                error_screen(message);
            }
            return;
        }
        if (i >= path.length) {
            error_screen("Missed finish");
            return;
        }

        char turn = path.turns[i];
        if (!maze_turn_open(&o, turn)) {
            snprintf(message, sizeof message, "Step %u: no %c", i + 1, turn);
            error_screen(message);
            return;
        }
        if (!drive_turn(&drive, &cal, turn, &o)) {
            error_screen("No line in turn");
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
