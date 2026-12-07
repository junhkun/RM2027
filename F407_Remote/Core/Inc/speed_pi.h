#ifndef SPEED_PI_H
#define SPEED_PI_H

typedef struct {
    float integral;
    float last_error;
} speed_pi_t;

float speed_pi_step(speed_pi_t *pi, float target, float measured, float kp, float ki);

#endif
