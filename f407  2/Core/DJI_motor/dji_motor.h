#ifndef _DJI_MOTOR_H
#define _DJI_MOTOR_H

#include "dji_motor_hal.h"

dji_motor_object_t *dji_motor_register(motor_config_t *config, void *control);
void dji_motor_control(void);
void dji_motor_relax(dji_motor_object_t *motor);
void dji_motor_enable(dji_motor_object_t *motor);
void dji_motot_rx_callback(CAN_HandleTypeDef *can, uint32_t id, uint8_t *data);

#endif /* _DJI_MOTOR_H */
