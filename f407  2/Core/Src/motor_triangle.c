#include "motor_triangle.h"
#include "dji_motor.h"
#include <stdbool.h>
#include <string.h>

enum
{
    MOTOR_ID = 1,                  // C620 电调 ID，支持 1 到 8
    FEEDBACK_ID = 0x200 + MOTOR_ID,
    CURRENT_MIN = 500,
    CURRENT_MAX = 1000,
    HALF_PERIOD_MS = 1000,
    SEND_PERIOD_MS = 2,
    FEEDBACK_TIMEOUT_MS = 20,
};
_Static_assert(MOTOR_ID >= 1 && MOTOR_ID <= 8, "C620 ID must be in [1, 8]");

CAN_HandleTypeDef hcan1;
dji_motor_object_t *motor;
volatile int16_t speed_rpm;
volatile int16_t motor_current_command;
volatile uint8_t motor_feedback_online;
volatile uint32_t motor_can_esr;
volatile uint32_t motor_tx_count;
volatile uint32_t motor_tx_errors;

static int16_t CurrentControl(dji_motor_measure_t measure)
{
    (void)measure; // 电流开环，转速只用于观察
    return motor_current_command;
}

CAN_HandleTypeDef *DjiMotorHal_FindCan(const char *name)
{
    return strcmp(name, CAN_CHASSIS) == 0 ? &hcan1 : NULL;
}

void DjiMotorHal_Send(CAN_HandleTypeDef *can, uint32_t id, uint8_t data[8])
{
    CAN_TxHeaderTypeDef header = {
        .StdId = id,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = 8,
    };
    uint32_t mailbox;

    if (HAL_CAN_GetTxMailboxesFreeLevel(can) != 0 &&
        HAL_CAN_AddTxMessage(can, &header, data, &mailbox) == HAL_OK)
    {
        ++motor_tx_count;
    }
    else
    {
        ++motor_tx_errors;
    }
}

HAL_StatusTypeDef MotorTriangle_Init(void)
{
    hcan1.Instance = CAN1;
    hcan1.Init = (CAN_InitTypeDef){
        .Prescaler = 3,
        .Mode = CAN_MODE_NORMAL,
        .SyncJumpWidth = CAN_SJW_1TQ,
        .TimeSeg1 = CAN_BS1_10TQ,
        .TimeSeg2 = CAN_BS2_3TQ,
        .AutoBusOff = ENABLE,
        .AutoRetransmission = DISABLE,
    };
    // APB1 42 MHz / (3 × (1 + 10 + 3)) = 1 Mbit/s。
    if (HAL_CAN_Init(&hcan1) != HAL_OK)
    {
        return HAL_ERROR;
    }

    CAN_FilterTypeDef filter = {
        .FilterIdHigh = FEEDBACK_ID << 5,
        .FilterMaskIdHigh = 0x7ff << 5,
        .FilterMaskIdLow = 0x0006, // 匹配 IDE、RTR，接收标准数据帧
        .FilterFIFOAssignment = CAN_FILTER_FIFO0,
        .FilterBank = 0,
        .FilterMode = CAN_FILTERMODE_IDMASK,
        .FilterScale = CAN_FILTERSCALE_32BIT,
        .FilterActivation = ENABLE,
        .SlaveStartFilterBank = 14,
    };
    motor_config_t config = {
        .motor_type = M3508,
        .can_name = CAN_CHASSIS,
        .rx_id = FEEDBACK_ID,
    };

    motor = dji_motor_register(&config, CurrentControl);
    if (motor == NULL || HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }
    dji_motor_relax(motor);

    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    if (can == &hcan1 &&
        HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, data) == HAL_OK &&
        header.IDE == CAN_ID_STD && header.RTR == CAN_RTR_DATA && header.DLC == 8)
    {
        // 库先匹配电机实例，再更新 motor->measure.speed_rpm 等字段。
        dji_motot_rx_callback(can, header.StdId, data);
        speed_rpm = motor->measure.speed_rpm;
    }
}

void MotorTriangle_Update(void)
{
    static uint32_t last_send_ms;
    static uint32_t phase_ms;

    // 先读 ISR 更新的时间戳，再读当前时间，避免刚到的反馈比 now 更新。
    const uint32_t frames = motor->feedback_frame_count;
    const uint32_t last_feedback_ms = motor->last_feedback_ms;
    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed = now - last_send_ms;
    if (elapsed < SEND_PERIOD_MS)
    {
        return;
    }
    last_send_ms = now;

    motor_can_esr = hcan1.Instance->ESR;
    const bool online = frames != 0 && now - last_feedback_ms < FEEDBACK_TIMEOUT_MS &&
                        (motor_can_esr & CAN_ESR_BOFF) == 0;
    if (online)
    {
        if (motor_feedback_online)
        {
            phase_ms = (phase_ms + elapsed) % (2U * HALF_PERIOD_MS);
        }
        else
        {
            phase_ms = 0;
            dji_motor_enable(motor);
        }
        const uint32_t ramp_ms = phase_ms <= HALF_PERIOD_MS
                                     ? phase_ms : 2U * HALF_PERIOD_MS - phase_ms;
        motor_current_command = (int16_t)(CURRENT_MIN +
                                (CURRENT_MAX - CURRENT_MIN) * ramp_ms / HALF_PERIOD_MS);
    }
    else
    {
        motor_current_command = 0;
        dji_motor_relax(motor);
    }
    motor_feedback_online = online;
    dji_motor_control();
}
