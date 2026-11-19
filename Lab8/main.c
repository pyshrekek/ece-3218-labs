#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <stdio.h>
#include "OLED.h"
#include "sensors.h"

#define RAW_SAMPLES   16   // readings averaged per update

static uint16_t sensor_values[SENSOR_COUNT];
static char text[OLED_TEXT_MAX + 1];

static const char *const sensor_names[SENSOR_COUNT] = {
    "DN1 L", "DN2  ", "DN3 C", "DN4  ", "DN5 R"
};

// Average of n readings, in ticks
static void read_average(uint16_t avg[SENSOR_COUNT], uint8_t n)
{
    uint32_t sum[SENSOR_COUNT] = { 0 };

    for (uint8_t k = 0; k < n; k++) {
        sensors_read(sensor_values);
        for (uint8_t i = 0; i < SENSOR_COUNT; i++)
            sum[i] += sensor_values[i];
    }
    for (uint8_t i = 0; i < SENSOR_COUNT; i++)
        avg[i] = (uint16_t)(sum[i] / n);
}

int main(void)
{
    uint16_t avg[SENSOR_COUNT];

    OLED_init();
    OLED_reset();
    OLED_clearDisplayRam();
    OLED_configureDefault();
    sensors_init();

    snprintf(text, sizeof text, "Raw avg%u (us)", RAW_SAMPLES);
    OLED_writeTextLine(0, text);

    for (;;) {
        read_average(avg, RAW_SAMPLES);
        for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
            snprintf(text, sizeof text, "%s %5uus", sensor_names[i],
                     avg[i] / SENSOR_TICKS_PER_US);
            OLED_writeTextLine(i + 2, text);
        }
    }
}
