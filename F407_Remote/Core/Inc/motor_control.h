#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "speed_pi.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MODE_STOPPED, MODE_FORWARD, MODE_REVERSE, MODE_SPEED, MODE_TEST, MODE_POSITION, MODE_REMOTE
} motor_mode_t;

typedef enum {
    FAULT_NONE, FAULT_FEEDBACK, FAULT_OVERSPEED, FAULT_CAN, FAULT_STANDSTILL,
    FAULT_INITIALIZATION, FAULT_POSITION
} motor_fault_t;

typedef struct {
    motor_mode_t mode;
    motor_mode_t next_key_mode;
    motor_mode_t pending;
    motor_fault_t fault;
    speed_pi_t pi;
    uint32_t last_feedback_ms;
    uint32_t feedback_since_ms;
    uint32_t mode_started_ms;
    uint32_t pending_ms;
    uint32_t still_since_ms;
    uint32_t key_changed_ms;
    int64_t encoder_counts;
    uint16_t last_encoder;
    int16_t rotor_rpm;
    float position_deg;
    float output_rpm;
    float speed_target_rpm;
    float position_target_deg;
    bool received;
    bool need_fresh_feedback;
    bool position_valid;
    bool still;
    bool key_sample;
    bool key_armed;
} motor_control_t;

bool motor_online(const motor_control_t *motor, uint32_t now);
bool motor_protected(const motor_control_t *motor, uint32_t now);
bool motor_ready(const motor_control_t *motor, uint32_t now);
void motor_check_link(motor_control_t *motor, uint32_t now);
bool motor_zero_position(motor_control_t *motor, uint32_t now);
void motor_feedback(motor_control_t *motor, uint16_t encoder, int16_t rpm, uint32_t now);
void motor_stop(motor_control_t *motor);
void motor_trip(motor_control_t *motor, motor_fault_t fault);
void motor_start(motor_control_t *motor, motor_mode_t mode, float target, uint32_t now);
void motor_key(motor_control_t *motor, bool pressed, bool inhibit, uint32_t now);
int16_t motor_tick(motor_control_t *motor, uint32_t now, float kp, float ki);

#endif
