#include "practice.h"

#include "dbus_remote.h"
#include "main.h"
#include "m3508_stm32f407.h"
#include "motor_control.h"
#include "practice_command.h"
#include "practice_settings.h"

#include <stdio.h>
#include <string.h>

#define FEEDBACK_ID 0x201u
#define LED_BLUE GPIO_PIN_10
#define LED_GREEN GPIO_PIN_11
#define LED_RED GPIO_PIN_12
#define LED_MASK (LED_BLUE | LED_GREEN | LED_RED)
#define ALL_MAILBOXES (CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2)
#define UART_IDLE_MS 2u
#define UART_LINE_TIMEOUT_MS 250u
#define UART_QUEUE_SIZE 256u

/* Global LinkScope symbols. Only the requested gains are intended for SWD writes. */
volatile uint16_t rotor_encoder;
volatile int16_t rotor_speed_rpm;
volatile int16_t torque_current_feedback;
volatile uint8_t motor_temperature_c;
volatile uint32_t feedback_frame_count;
volatile uint8_t feedback_online;
volatile uint8_t motion_ready;
volatile uint8_t remote_online;
volatile uint8_t remote_active;
volatile uint8_t remote_left_switch;
volatile int16_t remote_right_vertical;
volatile int16_t motor_current_command;
volatile uint8_t motion_mode;
volatile uint8_t motion_fault;
volatile uint32_t can1_error_status;
volatile float output_speed_rpm;
volatile float target_speed_rpm;
volatile float output_angle_deg;
volatile float target_angle_deg;
volatile uint8_t position_valid;
volatile float speed_kp = SPEED_KP_DEFAULT;
volatile float speed_ki = SPEED_KI_DEFAULT;
volatile float speed_kp_active = SPEED_KP_DEFAULT;
volatile float speed_ki_active = SPEED_KI_DEFAULT;
volatile uint8_t gain_rejected;
volatile uint32_t uart_reply_drops;

static CAN_HandleTypeDef can1;
static UART_HandleTypeDef uart1;
static m3508_bus_t motor_bus;
static m3508_motor_t *drive;
static motor_control_t motor = {.next_key_mode = MODE_FORWARD};
static dbus_control_t radio;
static uint32_t last_tick_ms;
static uint32_t last_uart_rx_ms;
static int16_t last_command;
static float active_kp = SPEED_KP_DEFAULT;
static float active_ki = SPEED_KI_DEFAULT;

static char line[32];
static size_t line_length;
static bool bad_line;
static bool saw_cr;
static bool line_ready;
static bool stop_inhibit;
static bool queued_motion;
static practice_command_t pending_command;
static char tx_queue[UART_QUEUE_SIZE];
static unsigned tx_head;
static unsigned tx_tail;

static void set_led(motor_mode_t mode)
{
    uint32_t pin = LED_RED;
    if (mode == MODE_FORWARD || (mode >= MODE_SPEED && motor.speed_target_rpm > 0.0f)) {
        pin = LED_GREEN;
    } else if (mode == MODE_REVERSE || (mode >= MODE_SPEED && motor.speed_target_rpm < 0.0f)) {
        pin = LED_BLUE;
    }
    GPIOH->BSRR = ((LED_MASK & ~pin) << 16u) | pin;
}

static void init_pins(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_CAN1_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {.Pin = LED_MASK, .Mode = GPIO_MODE_OUTPUT_PP};
    HAL_GPIO_Init(GPIOH, &gpio);
    set_led(MODE_STOPPED);
    gpio = (GPIO_InitTypeDef){.Pin = GPIO_PIN_0, .Mode = GPIO_MODE_INPUT, .Pull = GPIO_PULLUP};
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio = (GPIO_InitTypeDef){
        .Pin = GPIO_PIN_0 | GPIO_PIN_1, .Mode = GPIO_MODE_AF_PP,
        .Speed = GPIO_SPEED_FREQ_VERY_HIGH, .Alternate = GPIO_AF9_CAN1,
    };
    HAL_GPIO_Init(GPIOD, &gpio);
    gpio.Alternate = GPIO_AF7_USART1;
    gpio.Pin = GPIO_PIN_9;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_7;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &gpio);
}

void Practice_Init(void)
{
    init_pins();
    can1.Instance = CAN1;
    can1.Init = (CAN_InitTypeDef){
        .Prescaler = 3, .Mode = CAN_MODE_NORMAL, .SyncJumpWidth = CAN_SJW_1TQ,
        .TimeSeg1 = CAN_BS1_10TQ, .TimeSeg2 = CAN_BS2_3TQ, .AutoBusOff = ENABLE,
    };
    uart1.Instance = USART1;
    uart1.Init = (UART_InitTypeDef){
        .BaudRate = 115200u, .WordLength = UART_WORDLENGTH_8B,
        .StopBits = UART_STOPBITS_1, .Parity = UART_PARITY_NONE,
        .Mode = UART_MODE_TX_RX, .HwFlowCtl = UART_HWCONTROL_NONE,
        .OverSampling = UART_OVERSAMPLING_16,
    };
    drive = m3508_register(&motor_bus, 1u);
    if (drive == NULL || HAL_UART_Init(&uart1) != HAL_OK || !dbus_receiver_init() ||
        HAL_CAN_Init(&can1) != HAL_OK || m3508_stm32f407_start(&can1) != HAL_OK) {
        motion_fault = FAULT_INITIALIZATION;
        Error_Handler();
    }
    last_tick_ms = HAL_GetTick();
    motor.key_changed_ms = last_tick_ms;
}

static void poll_can(void)
{
    if (__HAL_CAN_GET_FLAG(&can1, CAN_FLAG_FOV0)) {
        __HAL_CAN_CLEAR_FLAG(&can1, CAN_FLAG_FOV0);
        motor.position_valid = false;
        motor_trip(&motor, FAULT_CAN);
    }
    const uint32_t pending = HAL_CAN_GetRxFifoFillLevel(&can1, CAN_RX_FIFO0);
    for (uint32_t i = 0; i < pending; ++i) {
        CAN_RxHeaderTypeDef header;
        uint8_t data[M3508_FRAME_SIZE];
        if (HAL_CAN_GetRxMessage(&can1, CAN_RX_FIFO0, &header, data) != HAL_OK) {
            motor_trip(&motor, FAULT_CAN);
            return;
        }
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA ||
            header.StdId != FEEDBACK_ID || header.DLC != M3508_FRAME_SIZE) {
            continue;
        }
        const uint32_t now = HAL_GetTick();
        if (m3508_receive(&motor_bus, header.StdId, data, header.DLC, now)) {
            rotor_encoder = drive->feedback.encoder;
            rotor_speed_rpm = drive->feedback.speed_rpm_raw;
            torque_current_feedback = drive->feedback.current_raw;
            motor_temperature_c = drive->feedback.temperature_c;
            ++feedback_frame_count;
            motor_feedback(&motor, drive->feedback.encoder, drive->feedback.speed_rpm_raw, now);
            output_speed_rpm = motor.output_rpm;
        }
    }
}

static void reply(const char *text)
{
    const unsigned free = (tx_tail + UART_QUEUE_SIZE - tx_head - 1u) % UART_QUEUE_SIZE;
    if (strlen(text) > free) {
        ++uart_reply_drops;
        return;
    }
    while (*text != '\0') {
        tx_queue[tx_head] = *text++;
        tx_head = (tx_head + 1u) % UART_QUEUE_SIZE;
    }
}

static void get_status(uint32_t now)
{
    char text[128];
    const float speed = motor.speed_target_rpm;
    const unsigned rpm = (unsigned)((speed < 0.0f ? -speed : speed) * 100.0f + 0.5f);
    const unsigned kp = (unsigned)(active_kp * 100.0f + 0.5f);
    const unsigned ki = (unsigned)(active_ki * 100.0f + 0.5f);
    snprintf(text, sizeof(text), "SPD=%s%u.%02u Kp=%u.%02u Ki=%u.%02u MODE=%u FAULT=%u READY=%u POS_VALID=%u RC_ON=%u RC_ACTIVE=%u\r\n",
             speed < 0.0f ? "-" : "", rpm / 100u, rpm % 100u,
             kp / 100u, kp % 100u, ki / 100u, ki % 100u,
             (unsigned)motor.mode, (unsigned)motor.fault, (unsigned)motor_ready(&motor, now),
             (unsigned)motor.position_valid, (unsigned)remote_online, (unsigned)remote_active);
    reply(text);
}

static void handle_command(practice_command_t command, uint32_t now)
{
    switch (command.kind) {
    case COMMAND_STOP:
        motor_stop(&motor);
        radio = (dbus_control_t){0};
        motor.next_key_mode = MODE_FORWARD;
        stop_inhibit = true;
        if (queued_motion) {
            queued_motion = false;
            reply("ERROR\r\n");
        }
        if (!motor_protected(&motor, now) && (can1.Instance->ESR & (CAN_ESR_EPVF | CAN_ESR_BOFF)) == 0u) {
            motor.fault = FAULT_NONE;
        }
        reply("OK\r\n");
        break;
    case COMMAND_GET:
        get_status(now);
        break;
    case COMMAND_ZERO:
        if (queued_motion || !motor_zero_position(&motor, now)) {
            reply("ERROR\r\n");
        } else {
            reply("OK\r\n");
        }
        break;
    case COMMAND_TEST:
    case COMMAND_SPEED:
    case COMMAND_POSITION:
        if (stop_inhibit || queued_motion || motor.mode == MODE_REMOTE ||
            !line_ready || !motor_ready(&motor, now)) {
            reply("ERROR\r\n");
        } else {
            pending_command = command;
            queued_motion = true;
        }
        break;
    default:
        reply("ERROR\r\n");
        break;
    }
}

static void start_pending_motion(uint32_t now)
{
    queued_motion = false;
    if (!motor_ready(&motor, now) || motor.mode == MODE_REMOTE ||
        (pending_command.kind == COMMAND_POSITION && !motor.position_valid)) {
        reply("ERROR\r\n");
        return;
    }
    static const motor_mode_t modes[] = {
        [COMMAND_SPEED] = MODE_SPEED, [COMMAND_TEST] = MODE_TEST, [COMMAND_POSITION] = MODE_POSITION,
    };
    motor_start(&motor, modes[pending_command.kind], pending_command.target, now);
    reply("OK\r\n");
}

static void poll_uart(uint32_t now)
{
    const bool ready = motor_ready(&motor, now);
    if (!ready) {
        line_ready = false;
        if (queued_motion) {
            queued_motion = false;
            reply("ERROR\r\n");
        }
    }
    if (now - last_uart_rx_ms >= UART_LINE_TIMEOUT_MS && (line_length != 0 || bad_line || saw_cr)) {
        line_length = 0;
        bad_line = false;
        saw_cr = false;
        line_ready = false;
        if (queued_motion) {
            queued_motion = false;
            reply("ERROR\r\n");
        }
    }
    const uint32_t status = USART1->SR;
    if ((status & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0u) {
        const unsigned byte = USART1->DR & 0xFFu;
        last_uart_rx_ms = now;
        if ((status & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0u) {
            bad_line = true;
        } else if (byte == '\n') {
            line[line_length] = '\0';
            const practice_command_t command = bad_line ? (practice_command_t){0} : practice_parse_command(line);
            handle_command(command, now);
            line_length = 0;
            bad_line = false;
            saw_cr = false;
            line_ready = false;
        } else if (byte == '\r' && !saw_cr) {
            saw_cr = true;
        } else if (byte < 32u || byte > 126u || saw_cr || line_length >= sizeof(line) - 1u) {
            bad_line = true;
        } else if (!bad_line) {
            if (line_length == 0) {
                line_ready = ready;
            }
            line[line_length++] = (char)byte;
        }
    } else if (now - last_uart_rx_ms >= UART_IDLE_MS) {
        stop_inhibit = false;
        if (queued_motion && line_length == 0 && !bad_line && !saw_cr) {
            start_pending_motion(now);
        }
    }
    if ((status & USART_SR_TXE) != 0u && tx_tail != tx_head) {
        USART1->DR = (uint8_t)tx_queue[tx_tail];
        tx_tail = (tx_tail + 1u) % UART_QUEUE_SIZE;
    }
}

static void read_gains(void)
{
    const float kp = speed_kp;
    const float ki = speed_ki;
    const bool valid = kp >= 0.0f && kp <= SPEED_KP_MAX && ki >= 0.0f && ki <= SPEED_KI_MAX;
    if (valid) {
        active_kp = kp;
        active_ki = ki;
    }
    speed_kp_active = active_kp;
    speed_ki_active = active_ki;
    gain_rejected = !valid;
}

static void poll_remote(uint32_t now)
{
    dbus_input_t input;
    const bool online = dbus_receiver_read(&input);
    remote_online = online;
    remote_left_switch = online ? input.left_switch : 0u;
    remote_right_vertical = online ? input.right_vertical : 0;
    const bool may_arm = !queued_motion && motor.mode == MODE_STOPPED &&
                         motor.pending == MODE_STOPPED && motor.still &&
                         now - motor.still_since_ms >= STANDSTILL_MS;
    dbus_control_step(&radio, &input, online && !stop_inhibit && motor_ready(&motor, now), may_arm);
    if (radio.active) {
        if (motor.mode != MODE_REMOTE) {
            motor_start(&motor, MODE_REMOTE, radio.target_rpm, now);
        } else {
            motor.speed_target_rpm = radio.target_rpm;
        }
    } else if (motor.mode == MODE_REMOTE) {
        motor_stop(&motor);
    }
    remote_active = radio.active;
}

static void publish_command(int16_t command, uint32_t now)
{
    if (!motor_online(&motor, now) && last_command == 0) {
        return;
    }
    if (command == 0 && last_command != 0) {
        HAL_CAN_AbortTxRequest(&can1, ALL_MAILBOXES);
    }
    m3508_set_enabled(drive, command != 0);
    m3508_set_current(drive, command);
    if (!m3508_send(&motor_bus, now, m3508_stm32f407_send, &can1)) {
        motor_trip(&motor, FAULT_CAN);
        m3508_set_enabled(drive, false);
        HAL_CAN_AbortTxRequest(&can1, ALL_MAILBOXES);
        command = 0;
    }
    last_command = command;
    motor_current_command = command;
}

void Practice_Poll(void)
{
    poll_can();
    const uint32_t now = HAL_GetTick();
    const uint32_t can_status = can1.Instance->ESR;
    can1_error_status = can_status;
    if ((can_status & (CAN_ESR_EPVF | CAN_ESR_BOFF)) != 0u) {
        motor_trip(&motor, FAULT_CAN);
    }
    motor_check_link(&motor, now);
    read_gains();
    poll_uart(now);
    const bool remote_was_active = motor.mode == MODE_REMOTE;
    poll_remote(now);
    const bool key_pressed = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET;
    motor_key(&motor, key_pressed, stop_inhibit || queued_motion || remote_was_active || radio.active, now);
    if (now - last_tick_ms >= CONTROL_PERIOD_MS) {
        last_tick_ms = now;
        publish_command(motor_tick(&motor, now, active_kp, active_ki), now);
    } else if (motor.mode == MODE_STOPPED && last_command != 0) {
        publish_command(0, now);
    }
    output_angle_deg = motor.position_deg;
    position_valid = motor.position_valid;
    target_speed_rpm = motor.speed_target_rpm;
    target_angle_deg = motor.position_target_deg;
    feedback_online = motor_online(&motor, now);
    motion_ready = motor_ready(&motor, now);
    motion_mode = (uint8_t)motor.mode;
    motion_fault = (uint8_t)motor.fault;
    set_led(motor.mode);
}
