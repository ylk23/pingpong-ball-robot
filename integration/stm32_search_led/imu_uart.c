#include "imu_uart.h"
#include "stm32f10x.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_usart.h"
#include "misc.h"
#include <math.h>
#include <string.h>

#define IMU_RING_SIZE 256U
#define IMU_MAX_FRAME 40U
#define IMU_RAD_TO_DEG 57.2957795f

#ifdef IMU_USART1_REMAP_PB6_PB7
#define IMU_USART USART1
#define IMU_USART_IRQn USART1_IRQn
#else
#define IMU_USART USART2
#define IMU_USART_IRQn USART2_IRQn
#endif
static volatile uint8_t ring[IMU_RING_SIZE];
static volatile uint16_t head, tail;
static volatile uint32_t rx_bytes, rx_errors, overflows;
static imu_diagnostics_t diag;
static imu_attitude_t latest;
static uint8_t frame[IMU_MAX_FRAME], frame_index, frame_length;
static uint32_t last_request_ms;

static void send_request(void)
{
    static const uint8_t request[] = {0x7E, 0x23, 0x07, 0x80, 0x26, 0x00, 0x4E};
    unsigned i;
    for (i = 0; i < sizeof(request); ++i) {
        while (USART_GetFlagStatus(IMU_USART, USART_FLAG_TXE) == RESET) {}
        USART_SendData(IMU_USART, request[i]);
    }
}

void imu_uart_init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;
    NVIC_InitTypeDef nvic;
    head = tail = 0;
    rx_bytes = rx_errors = overflows = 0;
    memset(&diag, 0, sizeof(diag));
    memset(&latest, 0, sizeof(latest));
    frame_index = frame_length = 0;
    last_request_ms = 0;
 #ifdef IMU_USART1_REMAP_PB6_PB7
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_AFIO | RCC_APB2Periph_USART1, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_USART1, ENABLE);
 #else
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
 #endif
    GPIO_StructInit(&gpio);
 #ifdef IMU_USART1_REMAP_PB6_PB7
    gpio.GPIO_Pin = GPIO_Pin_6;
 #else
    gpio.GPIO_Pin = GPIO_Pin_2;
 #endif
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
 #ifdef IMU_USART1_REMAP_PB6_PB7
    GPIO_Init(GPIOB, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_7;
 #else
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_3;
 #endif
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
 #ifdef IMU_USART1_REMAP_PB6_PB7
    GPIO_Init(GPIOB, &gpio);
 #else
    GPIO_Init(GPIOA, &gpio);
 #endif
    USART_DeInit(IMU_USART);
    USART_StructInit(&uart);
    uart.USART_BaudRate = 115200;
    uart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(IMU_USART, &uart);
    nvic.NVIC_IRQChannel = IMU_USART_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
    USART_ITConfig(IMU_USART, USART_IT_RXNE, ENABLE);
    USART_Cmd(IMU_USART, ENABLE);
}

void imu_uart_irq_handler(void)
{
    uint16_t status = IMU_USART->SR;
    uint8_t byte = (uint8_t)IMU_USART->DR; /* Reading SR then DR clears error flags. */
    uint16_t next;
    if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        ++rx_errors;
        return;
    }
    if (!(status & USART_SR_RXNE)) return;
    ++rx_bytes;
    next = (uint16_t)((head + 1U) & (IMU_RING_SIZE - 1U));
    if (next == tail) {
        ++overflows;
        return;
    }
    ring[head] = byte;
    head = next;
}

static int pop_byte(uint8_t *byte)
{
    uint16_t read = tail;
    if (read == head) return 0;
    *byte = ring[read];
    tail = (uint16_t)((read + 1U) & (IMU_RING_SIZE - 1U));
    return 1;
}

static void accept_frame(uint32_t now_ms)
{
    uint8_t sum = 0;
    unsigned i;
    float radians[3];
    for (i = 0; i + 1U < frame_length; ++i) sum = (uint8_t)(sum + frame[i]);
    if (sum != frame[frame_length - 1U]) {
        ++diag.bad_checksums;
        return;
    }
    ++diag.good_frames;
    if (frame_length != 17U || frame[3] != 0x26U) return;
    memcpy(&radians[0], &frame[4], 4);
    memcpy(&radians[1], &frame[8], 4);
    memcpy(&radians[2], &frame[12], 4);
    for (i = 0; i < 3U; ++i) {
        if (!isfinite(radians[i]) || fabsf(radians[i]) > 100.0f) return;
    }
    latest.roll_deg = radians[0] * IMU_RAD_TO_DEG;
    latest.pitch_deg = radians[1] * IMU_RAD_TO_DEG;
    latest.yaw_deg = radians[2] * IMU_RAD_TO_DEG;
    latest.timestamp_ms = now_ms;
    latest.euler_frames = ++diag.euler_frames;
    latest.valid = 1;
}

void imu_uart_process(uint32_t now_ms)
{
    uint8_t byte;
    while (pop_byte(&byte)) {
        if (frame_index == 0U) {
            if (byte == 0x7EU) frame[frame_index++] = byte;
        } else if (frame_index == 1U) {
            if (byte == 0x23U) frame[frame_index++] = byte;
            else frame_index = byte == 0x7EU ? 1U : 0U;
        } else if (frame_index == 2U) {
            if (byte < 5U || byte > IMU_MAX_FRAME) {
                ++diag.bad_lengths;
                frame_index = 0;
            } else {
                frame_length = byte;
                frame[frame_index++] = byte;
            }
        } else {
            frame[frame_index++] = byte;
            if (frame_index == frame_length) {
                accept_frame(now_ms);
                frame_index = 0;
            }
        }
    }
    /* Request data only when auto-report is absent or stale. Echoed requests
       are valid frames but never become attitude samples. */
    if ((!latest.valid || (uint32_t)(now_ms - latest.timestamp_ms) >= 1000U) &&
        (uint32_t)(now_ms - last_request_ms) >= 1000U) {
        send_request();
        last_request_ms = now_ms;
    }
}

int imu_uart_get(uint32_t now_ms, uint32_t max_age_ms, imu_attitude_t *out)
{
    if (!out) return 0;
    *out = latest;
    out->valid = latest.valid && (uint32_t)(now_ms - latest.timestamp_ms) <= max_age_ms;
    return out->valid;
}

void imu_uart_diagnostics(imu_diagnostics_t *out)
{
    if (!out) return;
    *out = diag;
    out->received_bytes = rx_bytes;
    out->uart_errors = rx_errors;
    out->ring_overflows = overflows;
}

#ifdef IMU_USART1_REMAP_PB6_PB7
void USART1_IRQHandler(void)
#else
void USART2_IRQHandler(void)
#endif
{
    imu_uart_irq_handler();
}
