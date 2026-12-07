#ifndef MOTOR_TRIANGLE_H
#define MOTOR_TRIANGLE_H

#include "stm32f4xx_hal.h"

extern CAN_HandleTypeDef hcan1;
extern volatile int16_t speed_rpm;

HAL_StatusTypeDef MotorTriangle_Init(void);
void MotorTriangle_Update(void);

#endif
