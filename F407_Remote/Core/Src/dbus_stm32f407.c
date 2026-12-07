#include "dbus_remote.h"
#include "main.h"
#include "practice_settings.h"

static uint8_t frame[DBUS_FRAME_SIZE];
static unsigned frame_length;
static bool aligned;
static bool frame_error;
static volatile dbus_input_t last_input;
static volatile uint32_t last_frame_ms;
static volatile bool valid;
static volatile bool lost_since_read;

bool dbus_receiver_init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {
        .Pin = GPIO_PIN_11, .Mode = GPIO_MODE_AF_PP, .Pull = GPIO_PULLUP,
        .Speed = GPIO_SPEED_FREQ_HIGH, .Alternate = GPIO_AF7_USART3,
    };
    HAL_GPIO_Init(GPIOC, &gpio);

    /* With parity enabled the F407 counts the parity bit in WordLength. */
    UART_HandleTypeDef uart = {
        .Instance = USART3,
        .Init = {
            .BaudRate = 100000u, .WordLength = UART_WORDLENGTH_9B,
            .StopBits = UART_STOPBITS_1, .Parity = UART_PARITY_EVEN,
            .Mode = UART_MODE_RX, .HwFlowCtl = UART_HWCONTROL_NONE,
            .OverSampling = UART_OVERSAMPLING_16,
        },
    };
    if (HAL_UART_Init(&uart) != HAL_OK) {
        return false;
    }
    USART3->CR3 |= USART_CR3_EIE;
    USART3->CR1 |= USART_CR1_RXNEIE | USART_CR1_IDLEIE | USART_CR1_PEIE;
    HAL_NVIC_SetPriority(USART3_IRQn, 5u, 0u);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    return true;
}

void USART3_IRQHandler(void)
{
    const uint32_t status = USART3->SR;
    const uint8_t byte = (uint8_t)USART3->DR;
    const uint32_t errors = USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE;
    if ((status & errors) != 0u) {
        frame_error = true;
        valid = false;
        lost_since_read = true;
    } else if ((status & USART_SR_RXNE) != 0u) {
        if (frame_length < sizeof(frame)) {
            frame[frame_length++] = byte;
        } else {
            frame_error = true;
        }
    }

    if ((status & USART_SR_IDLE) != 0u) {
        dbus_input_t input;
        if (aligned && !frame_error && frame_length == sizeof(frame) && dbus_decode(frame, &input)) {
            const uint32_t now = HAL_GetTick();
            if (valid && now - last_frame_ms >= REMOTE_TIMEOUT_MS) {
                lost_since_read = true;
            }
            last_input = input;
            last_frame_ms = now;
            valid = true;
        } else {
            valid = false;
            lost_since_read = true;
        }
        aligned = true;
        frame_length = 0;
        frame_error = false;
    }
}

bool dbus_receiver_read(dbus_input_t *input)
{
    /* Take one coherent snapshot without blocking the CAN or USART1 polls. */
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    const bool online = valid && !lost_since_read && now - last_frame_ms < REMOTE_TIMEOUT_MS;
    *input = last_input;
    lost_since_read = false;
    __set_PRIMASK(mask);
    return online;
}
