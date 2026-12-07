#include "motor_control.h"

#include "m3508.h"
#include "practice_settings.h"

#define ENCODER_COUNTS 8192
/* Include one tick of uncertainty when applying the half-turn sampling limit. */
#define MAX_ENCODER_GAP_MS ((30000u - 1u) / OVERSPEED_ROTOR_RPM - 1u)

static int32_t speed_magnitude(int16_t rpm)
{
    return rpm < 0 ? -(int32_t)rpm : rpm;
}

bool motor_online(const motor_control_t *motor, uint32_t now)
{
    return motor->received && now - motor->last_feedback_ms < M3508_FEEDBACK_TIMEOUT_MS;
}

bool motor_protected(const motor_control_t *motor, uint32_t now)
{
    return !motor_online(motor, now) || speed_magnitude(motor->rotor_rpm) >= OVERSPEED_ROTOR_RPM;
}

static bool feedback_stable(const motor_control_t *motor, uint32_t now)
{
    return !motor->need_fresh_feedback && !motor_protected(motor, now) &&
           now - motor->feedback_since_ms >= FEEDBACK_RECOVERY_MS;
}

bool motor_ready(const motor_control_t *motor, uint32_t now)
{
    return motor->fault == FAULT_NONE && feedback_stable(motor, now);
}

void motor_stop(motor_control_t *motor)
{
    motor->mode = MODE_STOPPED;
    motor->pending = MODE_STOPPED;
    motor->speed_target_rpm = 0.0f;
    motor->pi = (speed_pi_t){0};
}

void motor_trip(motor_control_t *motor, motor_fault_t fault)
{
    motor_stop(motor);
    motor->next_key_mode = MODE_FORWARD;
    motor->key_armed = false;
    if (fault == FAULT_CAN || fault == FAULT_FEEDBACK) {
        motor->need_fresh_feedback = true;
        motor->still = false;
        if (motor->fault == FAULT_OVERSPEED || motor->fault == FAULT_STANDSTILL) {
            return;
        }
    }
    motor->fault = fault;
}

void motor_check_link(motor_control_t *motor, uint32_t now)
{
    if (!motor_online(motor, now)) {
        if (motor->received && !motor->need_fresh_feedback) {
            motor_trip(motor, FAULT_FEEDBACK);
        }
        return;
    }

    if ((motor->fault == FAULT_CAN || motor->fault == FAULT_FEEDBACK ||
         motor->fault == FAULT_POSITION) && feedback_stable(motor, now)) {
        motor->fault = FAULT_NONE;
    }
}

bool motor_zero_position(motor_control_t *motor, uint32_t now)
{
    if (!motor_ready(motor, now) || motor->mode != MODE_STOPPED ||
        motor->pending != MODE_STOPPED || !motor->still ||
        now - motor->still_since_ms < STANDSTILL_MS) {
        return false;
    }
    motor->encoder_counts = 0;
    motor->position_deg = 0.0f;
    motor->position_target_deg = 0.0f;
    motor->position_valid = true;
    return true;
}

void motor_feedback(motor_control_t *motor, uint16_t encoder, int16_t rpm, uint32_t now)
{
    if (!motor->received) {
        motor->position_valid = true;
    } else if (motor->position_valid) {
        int32_t delta = (int32_t)encoder - motor->last_encoder;
        if (now - motor->last_feedback_ms > MAX_ENCODER_GAP_MS ||
            delta == ENCODER_COUNTS / 2 || delta == -ENCODER_COUNTS / 2) {
            motor->position_valid = false;
        } else {
            if (delta > ENCODER_COUNTS / 2) {
                delta -= ENCODER_COUNTS;
            } else if (delta < -ENCODER_COUNTS / 2) {
                delta += ENCODER_COUNTS;
            }
            motor->encoder_counts += delta;
            motor->position_deg = (float)motor->encoder_counts *
                                  (360.0f / (ENCODER_COUNTS * MOTOR_GEAR_RATIO));
        }
    }

    if (motor->received && !motor_online(motor, now)) {
        motor_trip(motor, FAULT_FEEDBACK);
    }
    if (!motor->received || motor->need_fresh_feedback) {
        motor->feedback_since_ms = now;
        motor->need_fresh_feedback = false;
    }
    const int32_t speed = speed_magnitude(rpm);
    if (speed >= OVERSPEED_ROTOR_RPM) {
        motor_trip(motor, FAULT_OVERSPEED);
    } else if (!motor->position_valid && motor->mode == MODE_POSITION) {
        motor_trip(motor, FAULT_POSITION);
        motor->feedback_since_ms = now;
    }
    if (speed > STANDSTILL_ROTOR_RPM || motor->mode != MODE_STOPPED) {
        motor->still = false;
    } else if (!motor->still || !motor_online(motor, now)) {
        motor->still = true;
        motor->still_since_ms = now;
    }

    motor->received = true;
    motor->last_encoder = encoder;
    motor->last_feedback_ms = now;
    motor->rotor_rpm = rpm;
    motor->output_rpm = rpm / MOTOR_GEAR_RATIO;
}

void motor_start(motor_control_t *motor, motor_mode_t mode, float target, uint32_t now)
{
    if (motor->mode != mode || mode == MODE_TEST) {
        motor_stop(motor);
    }
    motor->mode = mode;
    motor->mode_started_ms = now;
    motor->still = false;
    if (mode == MODE_POSITION) {
        motor->position_target_deg = target;
    } else if (mode == MODE_SPEED || mode == MODE_REMOTE) {
        motor->speed_target_rpm = target;
    }
}

void motor_key(motor_control_t *motor, bool pressed, bool inhibit, uint32_t now)
{
    if (pressed != motor->key_sample) {
        motor->key_sample = pressed;
        motor->key_changed_ms = now;
    }
    if (inhibit || !motor_ready(motor, now)) {
        motor->key_armed = false;
    } else if (now - motor->key_changed_ms >= KEY_DEBOUNCE_MS) {
        if (!pressed) {
            motor->key_armed = true;
        } else if (motor->key_armed) {
            motor->key_armed = false;
            if (motor->mode != MODE_STOPPED) {
                motor->still = false;
            }
            motor_stop(motor);
            motor->pending = motor->next_key_mode;
            motor->pending_ms = now;
            switch (motor->next_key_mode) {
            case MODE_FORWARD: motor->next_key_mode = MODE_REVERSE; break;
            case MODE_REVERSE: motor->next_key_mode = MODE_STOPPED; break;
            default: motor->next_key_mode = MODE_FORWARD; break;
            }
        }
    }
}

int16_t motor_tick(motor_control_t *motor, uint32_t now, float kp, float ki)
{
    static const float test_targets[] = {60.0f, 120.0f, -60.0f, 0.0f};
    const int16_t open_current = OPEN_LOOP_CURRENT < CURRENT_LIMIT ? OPEN_LOOP_CURRENT : CURRENT_LIMIT;
    if (!motor_ready(motor, now)) {
        return 0;
    }
    if (motor->pending != MODE_STOPPED) {
        if (now - motor->pending_ms >= REVERSE_WAIT_MS) {
            motor_trip(motor, FAULT_STANDSTILL);
        } else if (motor->still && now - motor->still_since_ms >= STANDSTILL_MS) {
            motor_start(motor, motor->pending, 0.0f, now);
        }
    }

    const uint32_t elapsed = now - motor->mode_started_ms;
    switch (motor->mode) {
    case MODE_FORWARD:
    case MODE_REVERSE:
        if (elapsed < OPEN_LOOP_MS) {
            return motor->mode == MODE_FORWARD ? open_current : -open_current;
        }
        motor_stop(motor);
        return 0;
    case MODE_TEST: {
        const uint32_t step = elapsed / TEST_STEP_MS;
        if (step >= sizeof(test_targets) / sizeof(test_targets[0])) {
            motor_stop(motor);
            return 0;
        }
        motor->speed_target_rpm = test_targets[step];
        break;
    }
    case MODE_POSITION: {
        const float rpm = POSITION_KP * (motor->position_target_deg - motor->position_deg);
        motor->speed_target_rpm = rpm > MAX_OUTPUT_RPM ? MAX_OUTPUT_RPM :
                                  rpm < -MAX_OUTPUT_RPM ? -MAX_OUTPUT_RPM : rpm;
        break;
    }
    case MODE_REMOTE:
        if (motor->speed_target_rpm == 0.0f) {
            motor->pi = (speed_pi_t){0};
            return 0;
        }
        break;
    case MODE_SPEED:
        break;
    default:
        return 0;
    }
    return (int16_t)speed_pi_step(&motor->pi, motor->speed_target_rpm, motor->output_rpm, kp, ki);
}
