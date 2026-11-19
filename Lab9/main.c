// ECE 3218 Lab 9: Sensorimotor Control of the Pololu 3pi+ Robot
//
// Line follower: Lab 8's sensor reading + Lab 7's PWM motor control, with
// a PID controller (follow.c) steering on the calibrated line position.
//
//   1. Put the robot on the line and press A. It spins left and right over
//      the line to calibrate every sensor's white and black times.
//   2. Press A to start following. Press A again to stop; the next press
//      starts again with the same calibration.
//
// All tuning values are the #defines below. They are shown on the OLED
// before each run so they can be copied into the notebook.

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>
#include <stdio.h>
#include "OLED.h"
#include "button.h"
#include "follow.h"
#include "line.h"
#include "motors.h"
#include "sensors.h"

// ---- Tuning ------------------------------------------------------------------

#define BASE_LEFT    125   // SL: straight-ahead duty, 125/255 = 49%
#define BASE_RIGHT   125   // SR: raise or lower one if the robot drifts
#define KP           70    // P gain / FOLLOW_GAIN_DIV (64)
#define KI           0     // I gain / FOLLOW_GAIN_DIV, on sum(error)/100
#define KD           520   // D gain / FOLLOW_GAIN_DIV
#define SPEED_MIN    -50   // inner wheel may reverse this much on sharp turns
#define SPEED_MAX    255   // outer wheel limit

// Calibration spin: right, left twice as long, right, at CAL_SPEED
#define CAL_SPEED    50
#define CAL_SPIN_MS  300

// Lab 7 found N = 1 (31.4 kHz) the smoothest and quietest PWM prescaler
#define PWM_PRESCALE PRESCALE_1

// -----------------------------------------------------------------------------

static const follow_gains_t gains = {
    .kp = KP, .ki = KI, .kd = KD,
    .base_left = BASE_LEFT, .base_right = BASE_RIGHT,
    .speed_min = SPEED_MIN, .speed_max = SPEED_MAX,
};

static uint16_t sensor_values[SENSOR_COUNT];
static char text[OLED_TEXT_MAX + 1];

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

// Spin at (left, right) for ms milliseconds, calibrating the whole time.
// Uses the sensor stopwatch, since each reading takes a different time.
static void spin_and_calibrate(line_cal_t *cal, int16_t left, int16_t right,
                               uint16_t ms)
{
    uint32_t elapsed_us = 0;

    motors_set_speed(left, right);
    sensors_read(sensor_values);        // starts the stopwatch
    line_cal_update(cal, sensor_values);

    while (elapsed_us < (uint32_t)ms * 1000) {
        elapsed_us += sensors_elapsed_us();
        sensors_read(sensor_values);
        line_cal_update(cal, sensor_values);
    }
}

// Spin over the line until every sensor has seen white and black.
static void calibrate(line_cal_t *cal)
{
    for (;;) {
        OLED_clearDisplayRam();
        line_text(0, "Put on line");
        line_text(7, "A = calibrate");
        button_a_wait();
        line_text(7, "Calibrating...");
        delay_ms(300);

        line_cal_reset(cal);
        spin_and_calibrate(cal,  CAL_SPEED, -CAL_SPEED, CAL_SPIN_MS);
        spin_and_calibrate(cal, -CAL_SPEED,  CAL_SPEED, 2 * CAL_SPIN_MS);
        spin_and_calibrate(cal,  CAL_SPEED, -CAL_SPEED, CAL_SPIN_MS);
        motors_brake();

        int8_t bad = line_cal_check(cal);
        if (bad < 0)
            return;

        snprintf(text, sizeof text, "DN%d not swept", bad + 1);
        OLED_writeTextLine(2, text);
        line_text(3, "A = try again");
        button_a_wait();
    }
}

// Show the tuning values, then wait for A.
static void ready_screen(void)
{
    OLED_clearDisplayRam();
    line_text(0, "Ready");
    snprintf(text, sizeof text, "Kp%d Ki%d Kd%d", KP, KI, KD);
    OLED_writeTextLine(2, text);
    snprintf(text, sizeof text, "  (/%d)", FOLLOW_GAIN_DIV);
    OLED_writeTextLine(3, text);
    snprintf(text, sizeof text, "Base %d %d", BASE_LEFT, BASE_RIGHT);
    OLED_writeTextLine(4, text);
    snprintf(text, sizeof text, "Lim %d..%d", SPEED_MIN, SPEED_MAX);
    OLED_writeTextLine(5, text);
    line_text(7, "A = go");
    button_a_wait();
    line_text(7, "A = stop");
    delay_ms(500);                      // time to get your hand clear
}

// Follow the line until A is pressed.
static void follow_line(const line_cal_t *cal)
{
    uint16_t dark[SENSOR_COUNT];
    follow_state_t state;
    int16_t x = 0, left, right;

    follow_reset(&state);

    while (!button_a_pressed()) {
        sensors_read(sensor_values);
        line_normalize(cal, sensor_values, dark);
        uint8_t found = line_position(dark, &x);

        follow_step(&gains, &state, found, x, &left, &right);
        motors_set_speed(left, right);
    }

    motors_brake();
    button_a_wait_release();
}

int main(void)
{
    line_cal_t cal;

    motors_init();
    motors_pwm_init(PWM_PRESCALE, 0);
    sensors_init();
    button_a_init();
    OLED_init();
    OLED_reset();
    OLED_clearDisplayRam();
    OLED_configureDefault();

    calibrate(&cal);
    for (;;) {
        ready_screen();
        follow_line(&cal);
    }
}
