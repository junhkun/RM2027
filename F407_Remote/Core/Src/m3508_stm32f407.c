#include "m3508_stm32f407.h"

#define CAN2_FIRST_FILTER_BANK 14u

HAL_StatusTypeDef m3508_stm32f407_start(CAN_HandleTypeDef *can)
{
    if (can == NULL || (can->Instance != CAN1 && can->Instance != CAN2)) {
        return HAL_ERROR;
    }

    /* Accept only the standard data frame for motor ID 1. */
    CAN_FilterTypeDef filter = {
        .FilterIdHigh = 0x201u << 5,
        .FilterMaskIdHigh = 0x7FFu << 5,
        .FilterMaskIdLow = 0x0006u, /* IDE and RTR */
        .FilterFIFOAssignment = CAN_FILTER_FIFO0,
        .FilterBank = (can->Instance == CAN1) ? 0u : CAN2_FIRST_FILTER_BANK,
        .FilterMode = CAN_FILTERMODE_IDMASK,
        .FilterScale = CAN_FILTERSCALE_32BIT,
        .FilterActivation = CAN_FILTER_ENABLE,
        .SlaveStartFilterBank = CAN2_FIRST_FILTER_BANK,
    };
    HAL_StatusTypeDef status = HAL_CAN_ConfigFilter(can, &filter);
    if (status != HAL_OK) {
        return status;
    }
    return HAL_CAN_Start(can);
}

bool m3508_stm32f407_send(void *context, uint16_t std_id,
                          const uint8_t data[M3508_FRAME_SIZE])
{
    CAN_HandleTypeDef *can = context;
    CAN_TxHeaderTypeDef header = {
        .StdId = std_id,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = M3508_FRAME_SIZE,
        .TransmitGlobalTime = DISABLE,
    };
    uint32_t mailbox;
    return HAL_CAN_AddTxMessage(can, &header, data, &mailbox) == HAL_OK;
}
