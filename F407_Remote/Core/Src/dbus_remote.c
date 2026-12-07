/* DBUS bit layout adapted from HNU_Embedded_Framework's rc_dbus.c. */
#include "dbus_remote.h"
#include "practice_settings.h"

#define DBUS_CHANNEL_CENTER 1024
#define DBUS_CHANNEL_MAX 660
#define DBUS_CHANNEL_VALID_LIMIT 700
#define DBUS_SWITCH_DOWN 2u
#define DBUS_SWITCH_MIDDLE 3u

static int16_t centered_channel(uint32_t value)
{
    return (int16_t)((int32_t)(value & 0x7ffu) - DBUS_CHANNEL_CENTER);
}

bool dbus_decode(const uint8_t frame[DBUS_FRAME_SIZE], dbus_input_t *input)
{
    const uint32_t b1 = frame[1], b2 = frame[2], b3 = frame[3];
    const uint32_t b4 = frame[4], b5 = frame[5];
    const int16_t channels[] = {
        centered_channel(frame[0] | b1 << 8),
        centered_channel(b1 >> 3 | b2 << 5),
        centered_channel(b2 >> 6 | b3 << 2 | b4 << 10),
        centered_channel(b4 >> 1 | b5 << 7),
    };
    const uint8_t left = (uint8_t)(b5 >> 6);
    const uint8_t right = (uint8_t)((b5 >> 4) & 3u);
    if (left == 0u || right == 0u) {
        return false;
    }
    for (unsigned i = 0; i < sizeof(channels) / sizeof(channels[0]); ++i) {
        if (channels[i] < -DBUS_CHANNEL_VALID_LIMIT || channels[i] > DBUS_CHANNEL_VALID_LIMIT) {
            return false;
        }
    }
    input->right_vertical = channels[1];
    input->left_switch = left;
    return true;
}

void dbus_control_step(dbus_control_t *control, const dbus_input_t *input,
                       bool enabled, bool may_arm)
{
    if (!enabled) {
        *control = (dbus_control_t){0};
        return;
    }
    if (input->left_switch != DBUS_SWITCH_MIDDLE) {
        control->active = false;
        control->target_rpm = 0.0f;
        control->saw_disarm = input->left_switch == DBUS_SWITCH_DOWN;
        return;
    }

    int16_t magnitude = input->right_vertical;
    if (magnitude < 0) {
        magnitude = -magnitude;
    }
    if (!control->active) {
        control->active = control->saw_disarm && may_arm && magnitude <= REMOTE_DEADBAND;
        control->saw_disarm = false;
    }
    if (!control->active || magnitude <= REMOTE_DEADBAND) {
        control->target_rpm = 0.0f;
        return;
    }
    if (magnitude > DBUS_CHANNEL_MAX) {
        magnitude = DBUS_CHANNEL_MAX;
    }
    const float speed = REMOTE_MAX_OUTPUT_RPM *
                        (magnitude - REMOTE_DEADBAND) / (DBUS_CHANNEL_MAX - REMOTE_DEADBAND);
    control->target_rpm = input->right_vertical < 0 ? -speed : speed;
}
