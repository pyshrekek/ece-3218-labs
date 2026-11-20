#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>
#include "encoders.h"

static volatile int16_t left_count, right_count;
static uint8_t left_a, left_b, right_a, right_b;    // last levels

static uint8_t read_left_b(void)  { return (PINE >> PE2) & 1; }
static uint8_t read_right_b(void) { return (PINF >> PF0) & 1; }
static uint8_t read_left_a(void)  { return ((PINB >> PB4) & 1) ^ read_left_b(); }
static uint8_t read_right_a(void) { return ((PINE >> PE6) & 1) ^ read_right_b(); }

// Quadrature step from the old (a, b) to the new (a, b): +1 one way, -1
// the other, 0 if nothing changed
static int8_t step(uint8_t old_a, uint8_t old_b, uint8_t a, uint8_t b)
{
    return (int8_t)((a ^ old_b) - (old_a ^ b));
}

// Left XOR signal changed
ISR(PCINT0_vect)
{
    uint8_t b = read_left_b();
    uint8_t a = read_left_a();
    left_count += step(left_a, left_b, a, b);
    left_a = a;
    left_b = b;
}

// Right XOR signal changed
ISR(INT6_vect)
{
    uint8_t b = read_right_b();
    uint8_t a = read_right_a();
    right_count += step(right_a, right_b, a, b);
    right_a = a;
    right_b = b;
}

void encoders_init(void)
{
    // Inputs with pull-ups
    DDRB &= ~(1 << PB4);
    PORTB |= (1 << PB4);
    DDRE &= ~((1 << PE2) | (1 << PE6));
    PORTE |= (1 << PE2) | (1 << PE6);
    DDRF &= ~(1 << PF0);
    PORTF |= (1 << PF0);

    left_a = read_left_a();
    left_b = read_left_b();
    right_a = read_right_a();
    right_b = read_right_b();

    // Left: pin change interrupt on PCINT4 only
    PCMSK0 = (1 << PCINT4);
    PCIFR = (1 << PCIF0);
    PCICR |= (1 << PCIE0);

    // Right: INT6 on any edge (ISC61:60 = 01)
    EICRB = (EICRB & ~((1 << ISC61) | (1 << ISC60))) | (1 << ISC60);
    EIFR = (1 << INTF6);
    EIMSK |= (1 << INT6);

    encoders_reset();
    sei();
}

void encoders_reset(void)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        left_count = 0;
        right_count = 0;
    }
}

void encoders_read(int16_t *left, int16_t *right)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        *left = left_count;
        *right = right_count;
    }
}
