/* Adapted from HNU_Embedded_Framework's DJI motor driver.
 * Original copyright (c) 2022 HNU YueLu EC all rights reserved.
 */
#ifndef M3508_H
#define M3508_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define M3508_MOTOR_COUNT 8u
#define M3508_FRAME_SIZE 8u
#define M3508_CURRENT_MAX 16384
#define M3508_FEEDBACK_TIMEOUT_MS 20u

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t encoder;      /* Rotor encoder, 0 through 8191. */
    int16_t speed_rpm_raw;
    int16_t current_raw;   /* C620 feedback units. */
    uint8_t temperature_c;
    float speed_rpm;       /* Filtered rotor speed. */
    float current_filtered;
    float angle_deg;       /* Rotor angle within one turn. */
    int32_t turns;
    float total_angle_deg;
    uint32_t updated_ms;
    bool received;
} m3508_feedback_t;

typedef struct {
    m3508_feedback_t feedback;
    int16_t current_command;
    bool registered;
    bool enabled;
} m3508_motor_t;

/* Zero-initialize one instance per CAN bus. Access it from one execution context. */
typedef struct {
    m3508_motor_t motors[M3508_MOTOR_COUNT];
} m3508_bus_t;

/* The callback consumes the payload during the call and returns true on success. */
typedef bool (*m3508_can_send_t)(void *context, uint16_t std_id,
                                 const uint8_t data[M3508_FRAME_SIZE]);

/* Use the C620 ID (1 through 8). Returns NULL for invalid or duplicate IDs. */
m3508_motor_t *m3508_register(m3508_bus_t *bus, uint8_t motor_id);

/* Call motor functions with a pointer returned by m3508_register(). */
void m3508_set_enabled(m3508_motor_t *motor, bool enabled);
void m3508_set_current(m3508_motor_t *motor, int32_t current);
bool m3508_is_online(const m3508_motor_t *motor, uint32_t now_ms);

/* Pass only standard data frames. Returns true when feedback was updated. */
bool m3508_receive(m3508_bus_t *bus, uint32_t std_id, const uint8_t *data,
                   size_t length, uint32_t now_ms);

/* Sends one frame per registered group. Returns false if any send fails. */
bool m3508_send(const m3508_bus_t *bus, uint32_t now_ms,
                m3508_can_send_t send_frame, void *context);

#ifdef __cplusplus
}
#endif

#endif
