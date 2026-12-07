#include "dji_motor.h"

#define DJI_MOTOR_CNT 1
#define SPEED_SMOOTH_COEF 0.85f
#define CURRENT_SMOOTH_COEF 0.9f
#define ECD_ANGLE_COEF_DJI 0.043945f

static dji_motor_object_t motor_objects[DJI_MOTOR_CNT];
static dji_motor_object_t *dji_motor_obj[DJI_MOTOR_CNT];
static uint8_t motor_count;
static uint8_t sender_enable_flag[6];
static uint8_t send_data[6][8];
static const uint16_t send_id[3] = {0x1ff, 0x200, 0x2ff};

static void motor_send_grouping(dji_motor_object_t *motor)
{
    const uint8_t motor_id = (uint8_t)(motor->rx_id - 0x200);
    if (motor_id <= 4)
    {
        motor->message_num = (uint8_t)(motor_id - 1);
        motor->send_group = 1;
    }
    else
    {
        motor->message_num = (uint8_t)(motor_id - 5);
        motor->send_group = 0;
    }
    sender_enable_flag[motor->send_group] = 1;
}

static void decode_dji_motor(dji_motor_object_t *motor, uint8_t *data)
{
    dji_motor_measure_t *measure = &motor->measure;
    measure->last_ecd = measure->ecd;
    measure->ecd = (uint16_t)((uint16_t)data[0] << 8 | data[1]);
    measure->angle_single_round = ECD_ANGLE_COEF_DJI * (float)measure->ecd;
    measure->speed_rpm = (int16_t)((1.0f - SPEED_SMOOTH_COEF) * measure->speed_rpm +
                                   SPEED_SMOOTH_COEF * (int16_t)((uint16_t)data[2] << 8 | data[3]));
    measure->speed_aps = (1.0f - SPEED_SMOOTH_COEF) * measure->speed_aps +
                         RPM_2_ANGLE_PER_SEC * SPEED_SMOOTH_COEF *
                             (int16_t)((uint16_t)data[2] << 8 | data[3]);
    measure->real_current = (int16_t)((1.0f - CURRENT_SMOOTH_COEF) * measure->real_current +
                                      CURRENT_SMOOTH_COEF *
                                          (int16_t)((uint16_t)data[4] << 8 | data[5]));
    measure->temperature = data[6];
    measure->speed_rad = (int16_t)(measure->speed_rpm * 0.10472f);

    const int32_t delta = (int32_t)measure->ecd - measure->last_ecd;
    if (delta > 4096)
    {
        --measure->total_round;
    }
    else if (delta < -4096)
    {
        ++measure->total_round;
    }
    measure->total_angle = measure->total_round * 360.0f + measure->angle_single_round;
    ++motor->feedback_frame_count;
    motor->last_feedback_ms = HAL_GetTick();
}

void dji_motot_rx_callback(CAN_HandleTypeDef *can, uint32_t id, uint8_t *data)
{
    for (uint8_t i = 0; i < motor_count; ++i)
    {
        dji_motor_object_t *motor = dji_motor_obj[i];
        if (motor->can_dev == can && motor->rx_id == id)
        {
            decode_dji_motor(motor, data);
        }
    }
}

dji_motor_object_t *dji_motor_register(motor_config_t *config, void *control)
{
    if (motor_count >= DJI_MOTOR_CNT || config == NULL || control == NULL ||
        config->motor_type != M3508 || config->rx_id < 0x201 || config->rx_id > 0x208)
    {
        return NULL;
    }
    for (uint8_t i = 0; i < motor_count; ++i)
    {
        if (dji_motor_obj[i]->rx_id == config->rx_id &&
            dji_motor_obj[i]->can_dev == DjiMotorHal_FindCan(config->can_name))
        {
            return NULL;
        }
    }

    dji_motor_object_t *motor = &motor_objects[motor_count];
    motor->can_dev = DjiMotorHal_FindCan(config->can_name);
    motor->motor_type = config->motor_type;
    motor->rx_id = config->rx_id;
    motor->control = (int16_t (*)(dji_motor_measure_t))control;
    if (motor->can_dev == NULL)
    {
        return NULL;
    }
    motor_send_grouping(motor);
    dji_motor_obj[motor_count++] = motor;
    dji_motor_enable(motor);
    return motor;
}

void dji_motor_relax(dji_motor_object_t *motor)
{
    motor->stop_flag = MOTOR_STOP;
}

void dji_motor_enable(dji_motor_object_t *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

void dji_motor_control(void)
{
    for (uint8_t i = 0; i < motor_count; ++i)
    {
        dji_motor_object_t *motor = dji_motor_obj[i];
        const int16_t current = motor->stop_flag == MOTOR_ENALBED
                                    ? motor->control(motor->measure)
                                    : 0;
        const uint8_t offset = (uint8_t)(2 * motor->message_num);
        send_data[motor->send_group][offset] = (uint8_t)(current >> 8);
        send_data[motor->send_group][offset + 1] = (uint8_t)current;
    }
    for (uint8_t group = 0; group < 6; ++group)
    {
        if (sender_enable_flag[group])
        {
            const uint8_t can_index = group < 3 ? 0 : 1;
            const uint8_t id_index = group % 3;
            DjiMotorHal_Send(DjiMotorHal_FindCan(can_index == 0 ? CAN_CHASSIS : CAN_GIMBAL),
                             send_id[id_index], send_data[group]);
        }
    }
}
