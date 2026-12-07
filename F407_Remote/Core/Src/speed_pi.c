/* PI adapted from HNU YueLu EC's pid.c (Wang Hongxi, modified by neozng).
 * Original copyright (c) 2022 HNU YueLu EC all rights reserved.
 */
#include "speed_pi.h"
#include "practice_settings.h"

static float clamp_current(float value)
{
    if (value > CURRENT_LIMIT) {
        return CURRENT_LIMIT;
    }
    if (value < -CURRENT_LIMIT) {
        return -CURRENT_LIMIT;
    }
    return value;
}

float speed_pi_step(speed_pi_t *pi, float target, float measured, float kp, float ki)
{
    const float dt = CONTROL_PERIOD_MS / 1000.0f;
    const float error = target - measured;
    const float proportional = kp * error;
    const float increment = ki * (error + pi->last_error) * (0.5f * dt);
    const float candidate = ki > 0.0f ? clamp_current(pi->integral + increment) : 0.0f;
    const float output = proportional + candidate;

    /* Reject integration only when it would drive the saturated output farther out. */
    if (ki == 0.0f || !((output > CURRENT_LIMIT && increment > 0.0f) ||
                        (output < -CURRENT_LIMIT && increment < 0.0f))) {
        pi->integral = candidate;
    }
    pi->last_error = error;
    return clamp_current(proportional + pi->integral);
}
