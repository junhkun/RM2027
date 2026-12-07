#ifndef DBUS_REMOTE_H
#define DBUS_REMOTE_H

#include <stdbool.h>
#include <stdint.h>

#define DBUS_FRAME_SIZE 18u

typedef struct {
    int16_t right_vertical;
    uint8_t left_switch;
} dbus_input_t;

typedef struct {
    bool saw_disarm;
    bool active;
    float target_rpm;
} dbus_control_t;

bool dbus_decode(const uint8_t frame[DBUS_FRAME_SIZE], dbus_input_t *input);
void dbus_control_step(dbus_control_t *control, const dbus_input_t *input,
                       bool enabled, bool may_arm);
bool dbus_receiver_init(void);
bool dbus_receiver_read(dbus_input_t *input);

#endif
