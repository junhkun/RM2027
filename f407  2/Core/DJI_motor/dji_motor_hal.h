#ifndef DJI_MOTOR_HAL_H
#define DJI_MOTOR_HAL_H

#include "stm32f4xx_hal.h"

#define CAN_CHASSIS "can1"
#define CAN_GIMBAL "can2"
#define RPM_2_ANGLE_PER_SEC 6.0f

typedef enum
{
    MOTOR_STOP = 0,
    MOTOR_ENALBED = 1,
} motor_working_type_e;

typedef enum
{
    MOTOR_TYPE_NONE = 0,
    GM6020,
    M3508,
    M2006,
} motor_type_e;

typedef struct
{
    motor_type_e motor_type;
    const char *can_name;
    uint32_t tx_id;
    uint32_t rx_id;
    void *controller;
} motor_config_t;

typedef struct
{
    float angle_single_round;
    float speed_aps;
    float total_angle;
    int32_t total_round;
    float target;
    uint16_t ecd;
    uint16_t last_ecd;
    int16_t speed_rpm;
    int16_t speed_rad;
    int16_t real_current;
    uint8_t temperature;
} dji_motor_measure_t;

typedef struct dji_motor_object
{
    CAN_HandleTypeDef *can_dev;
    dji_motor_measure_t measure;
    uint32_t tx_id;
    uint32_t rx_id;
    uint8_t send_group;
    uint8_t message_num;
    motor_type_e motor_type;
    motor_working_type_e stop_flag;
    void *controller;
    int16_t (*control)(dji_motor_measure_t measure);
    volatile uint32_t feedback_frame_count;
    volatile uint32_t last_feedback_ms;
} dji_motor_object_t;

CAN_HandleTypeDef *DjiMotorHal_FindCan(const char *name);
void DjiMotorHal_Send(CAN_HandleTypeDef *can, uint32_t id, uint8_t data[8]);

#endif
