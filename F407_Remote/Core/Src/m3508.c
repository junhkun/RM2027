/* Adapted from HNU_Embedded_Framework's DJI motor driver.
 * Original copyright (c) 2022 HNU YueLu EC all rights reserved.
 */
#include "m3508.h"

#define M3508_FEEDBACK_BASE 0x200u
#define M3508_FIRST_GROUP_ID 0x200u
#define M3508_SECOND_GROUP_ID 0x1FFu
#define M3508_MOTORS_PER_GROUP 4u
#define M3508_ENCODER_COUNTS 8192u
#define M3508_SPEED_FILTER 0.85f
#define M3508_CURRENT_FILTER 0.90f

static int16_t read_signed_be(const uint8_t *data)
{
    int32_t value = ((int32_t)data[0] << 8) | data[1];
    if (value >= 32768) {
        value -= 65536;
    }
    return (int16_t)value;
}

m3508_motor_t *m3508_register(m3508_bus_t *bus, uint8_t motor_id)
{
    if (motor_id == 0 || motor_id > M3508_MOTOR_COUNT) {
        return NULL;
    }

    m3508_motor_t *motor = &bus->motors[motor_id - 1u];
    if (motor->registered) {
        return NULL;
    }
    motor->registered = true;
    return motor;
}

void m3508_set_enabled(m3508_motor_t *motor, bool enabled)
{
    motor->enabled = enabled;
    if (!enabled) {
        motor->current_command = 0;
    }
}

void m3508_set_current(m3508_motor_t *motor, int32_t current)
{
    if (current > M3508_CURRENT_MAX) {
        current = M3508_CURRENT_MAX;
    } else if (current < -M3508_CURRENT_MAX) {
        current = -M3508_CURRENT_MAX;
    }
    motor->current_command = (int16_t)current;
}

bool m3508_is_online(const m3508_motor_t *motor, uint32_t now_ms)
{
    return motor->feedback.received &&
           (uint32_t)(now_ms - motor->feedback.updated_ms) < M3508_FEEDBACK_TIMEOUT_MS;
}

bool m3508_receive(m3508_bus_t *bus, uint32_t std_id, const uint8_t *data,
                   size_t length, uint32_t now_ms)
{
    if (std_id <= M3508_FEEDBACK_BASE ||
        std_id > M3508_FEEDBACK_BASE + M3508_MOTOR_COUNT ||
        length != M3508_FRAME_SIZE || data == NULL) {
        return false;
    }

    m3508_motor_t *motor = &bus->motors[std_id - M3508_FEEDBACK_BASE - 1u];
    uint16_t encoder = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    if (!motor->registered || encoder >= M3508_ENCODER_COUNTS) {
        return false;
    }

    m3508_feedback_t *feedback = &motor->feedback;
    feedback->speed_rpm_raw = read_signed_be(&data[2]);
    feedback->current_raw = read_signed_be(&data[4]);
    if (m3508_is_online(motor, now_ms)) {
        int32_t delta = (int32_t)encoder - feedback->encoder;
        if (delta > (int32_t)(M3508_ENCODER_COUNTS / 2u)) {
            --feedback->turns;
        } else if (delta < -(int32_t)(M3508_ENCODER_COUNTS / 2u)) {
            ++feedback->turns;
        }
        feedback->speed_rpm += M3508_SPEED_FILTER *
                               (feedback->speed_rpm_raw - feedback->speed_rpm);
        feedback->current_filtered += M3508_CURRENT_FILTER *
                                      (feedback->current_raw - feedback->current_filtered);
    } else {
        feedback->speed_rpm = feedback->speed_rpm_raw;
        feedback->current_filtered = feedback->current_raw;
    }

    feedback->encoder = encoder;
    feedback->temperature_c = data[6];
    feedback->angle_deg = encoder * (360.0f / M3508_ENCODER_COUNTS);
    feedback->total_angle_deg = 360.0f * (float)feedback->turns + feedback->angle_deg;
    feedback->updated_ms = now_ms;
    feedback->received = true;
    return true;
}

bool m3508_send(const m3508_bus_t *bus, uint32_t now_ms,
                m3508_can_send_t send_frame, void *context)
{
    static const uint16_t group_ids[] = {M3508_FIRST_GROUP_ID, M3508_SECOND_GROUP_ID};
    bool success = true;
    for (size_t group = 0; group < sizeof(group_ids) / sizeof(group_ids[0]); ++group) {
        uint8_t data[M3508_FRAME_SIZE] = {0};
        bool group_active = false;
        for (size_t slot = 0; slot < M3508_MOTORS_PER_GROUP; ++slot) {
            const m3508_motor_t *motor = &bus->motors[group * M3508_MOTORS_PER_GROUP + slot];
            if (!motor->registered) {
                continue;
            }
            group_active = true;
            if (motor->enabled && m3508_is_online(motor, now_ms)) {
                uint16_t command = (uint16_t)motor->current_command;
                data[2u * slot] = (uint8_t)(command >> 8);
                data[2u * slot + 1u] = (uint8_t)command;
            }
        }

        if (group_active && !send_frame(context, group_ids[group], data)) {
            success = false;
        }
    }
    return success;
}
