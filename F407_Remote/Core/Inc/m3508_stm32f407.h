#ifndef M3508_STM32F407_H
#define M3508_STM32F407_H

#include "m3508.h"
#include "stm32f4xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* After MX_CANx_Init(), configures bank 0 for CAN1 or bank 14 for CAN2 and starts CAN. */
HAL_StatusTypeDef m3508_stm32f407_start(CAN_HandleTypeDef *can);

/* Use as the m3508_send() callback with a CAN_HandleTypeDef pointer as context. */
bool m3508_stm32f407_send(void *context, uint16_t std_id,
                          const uint8_t data[M3508_FRAME_SIZE]);

#ifdef __cplusplus
}
#endif

#endif
