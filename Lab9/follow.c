#include "follow.h"

static int32_t clamp32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void follow_reset(follow_state_t *st)
{
    st->last_x = 0;
    for (uint8_t i = 0; i < FOLLOW_D_WINDOW; i++)
        st->history[i] = 0;
    st->next = 0;
    st->integral = 0;
    st->started = 0;
}

void follow_step(const follow_gains_t *g, follow_state_t *st,
                 uint8_t found, int16_t x, int16_t *left, int16_t *right)
{
    int16_t error;

    if (found) {
        error = x;
        st->last_x = x;
    } else {
        error = st->last_x < 0 ? -FOLLOW_LOST_X : FOLLOW_LOST_X;
    }

    // No derivative kick on the first step
    if (!st->started) {
        for (uint8_t i = 0; i < FOLLOW_D_WINDOW; i++)
            st->history[i] = error;
        st->started = 1;
    }

    // Swap the oldest error for this one
    int16_t oldest = st->history[st->next];
    st->history[st->next] = error;
    st->next = (st->next + 1) % FOLLOW_D_WINDOW;

    st->integral = clamp32(st->integral + error,
                           -FOLLOW_I_LIMIT, FOLLOW_I_LIMIT);

    int32_t correction = ((int32_t)g->kp * error
                        + (int32_t)g->ki * st->integral / 100
                        + (int32_t)g->kd * (error - oldest) / FOLLOW_D_WINDOW)
                        / FOLLOW_GAIN_DIV;

    *left  = (int16_t)clamp32(g->base_left  + correction,
                              g->speed_min, g->speed_max);
    *right = (int16_t)clamp32(g->base_right - correction,
                              g->speed_min, g->speed_max);
}
