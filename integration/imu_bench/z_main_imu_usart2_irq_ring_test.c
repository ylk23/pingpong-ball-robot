/* KPZ32 IMU link test using the vendor tutorial's IRQ + ring-buffer pattern.
 * IMU TX -> PA3 (USART2_RX), IMU RX -> PA2 (USART2_TX), common GND.
 * The board's USB/USART1 prints diagnostics at 115200 8N1.
 * This test sends no motor commands and changes no IMU calibration settings.
 */
#include "z_rcc.h"
#include "z_global.h"
#include "z_usart.h"
#include "z_timer.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define RX_RING_SIZE 256U
static volatile uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_write;
static volatile uint16_t rx_read;
static volatile uint32_t received_bytes;
static volatile uint32_t uart_errors;
static volatile uint32_t ring_overflows;
static volatile uint32_t overrun_errors;
static volatile uint32_t framing_errors;
static volatile uint32_t noise_errors;
static volatile uint8_t first_bytes[8];

void imu_test_rx_byte(u8 byte, u16 status)
{
    uint16_t next;
    if (status & USART_SR_ORE) overrun_errors++;
    if (status & USART_SR_FE) framing_errors++;
    if (status & USART_SR_NE) noise_errors++;
    if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE))
        uart_errors++;
    if (!(status & USART_SR_RXNE)) return;
    if (received_bytes < sizeof(first_bytes)) first_bytes[received_bytes] = byte;
    received_bytes++;
    if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) return;
    next = (uint16_t)((rx_write + 1U) & (RX_RING_SIZE - 1U));
    if (next == rx_read) {
        ring_overflows++;
        return;
    }
    rx_ring[rx_write] = byte;
    rx_write = next;
}

static int rx_pop(uint8_t *byte)
{
    uint16_t read_index = rx_read;
    if (read_index == rx_write) return 0;
    *byte = rx_ring[read_index];
    rx_read = (uint16_t)((read_index + 1U) & (RX_RING_SIZE - 1U));
    return 1;
}

static uint8_t state;
static uint8_t frame_length;
static uint8_t frame_function;
static uint8_t payload_length;
static uint8_t payload_index;
static uint8_t payload[35];
static uint8_t checksum;
static uint32_t good_frames;
static uint32_t euler_frames;
static uint32_t bad_checksums;
static uint32_t bad_lengths;
static uint32_t request_count;
static uint32_t last_euler_ms;
static int32_t roll_cdeg;
static int32_t pitch_cdeg;
static int32_t yaw_cdeg;

static int32_t read_cdeg(const uint8_t *src)
{
    float radians;
    memcpy(&radians, src, sizeof(radians));
    if (!(radians == radians) || radians < -100.0f || radians > 100.0f)
        return INT32_MIN;
    /* Vendor Python and STM32 examples convert Euler radians to degrees. */
    return (int32_t)(radians * 5729.57795f);
}

static void parse_byte(uint8_t byte)
{
    switch (state) {
    case 0:
        if (byte == 0x7E) state = 1;
        break;
    case 1:
        state = (byte == 0x23) ? 2 : ((byte == 0x7E) ? 1 : 0);
        break;
    case 2:
        frame_length = byte;
        if (frame_length < 5 || frame_length > 40) {
            bad_lengths++;
            state = 0;
        } else {
            payload_length = frame_length - 5;
            checksum = (uint8_t)(0x7E + 0x23 + frame_length);
            state = 3;
        }
        break;
    case 3:
        frame_function = byte;
        checksum = (uint8_t)(checksum + byte);
        payload_index = 0;
        state = payload_length ? 4 : 5;
        break;
    case 4:
        payload[payload_index++] = byte;
        checksum = (uint8_t)(checksum + byte);
        if (payload_index >= payload_length) state = 5;
        break;
    case 5:
        if (byte == checksum) {
            good_frames++;
            if (frame_function == 0x26 && payload_length == 12) {
                int32_t roll = read_cdeg(&payload[0]);
                int32_t pitch = read_cdeg(&payload[4]);
                int32_t yaw = read_cdeg(&payload[8]);
                if (roll != INT32_MIN && pitch != INT32_MIN && yaw != INT32_MIN) {
                    roll_cdeg = roll;
                    pitch_cdeg = pitch;
                    yaw_cdeg = yaw;
                    euler_frames++;
                    last_euler_ms = millis();
                }
            }
        } else {
            bad_checksums++;
        }
        state = 0;
        break;
    default:
        state = 0;
        break;
    }
}

static void format_angle(char *out, size_t size, int32_t value)
{
    uint32_t absolute = (value < 0) ? (uint32_t)(-value) : (uint32_t)value;
    snprintf(out, size, "%s%lu.%02lu", value < 0 ? "-" : "",
             (unsigned long)(absolute / 100),
             (unsigned long)(absolute % 100));
}

int main(void)
{
    uint32_t last_print_ms = 0;
    uint32_t last_request_ms = 0;
    char line[180];
    char first_hex[25];
    char roll[18], pitch[18], yaw[18];
    static const uint8_t request_euler[] = {0x7E, 0x23, 0x07, 0x80, 0x26, 0x00, 0x4E};

    __disable_irq();
    tb_rcc_init();
    tb_global_init();
    tb_usart1_init(115200);
    tb_usart2_init(115200);
    /* This test's USART2 IRQ stores bytes in the ring instead of parsing them. */
    SysTick_Int_Init();
    __enable_irq();

    uart1_send_str((u8 *)"IMU USART2 IRQ RING TEST: TX->PA3 RX->PA2 GND shared USB 115200 8N1.\r\n");
    while (1) {
        uint32_t now;
        uint8_t byte;
        while (rx_pop(&byte)) parse_byte(byte);

        now = millis();
        if ((euler_frames == 0 || (uint32_t)(now - last_euler_ms) >= 1000U) &&
            (uint32_t)(now - last_request_ms) >= 1000U) {
            /* Read-only Euler-angle request, for IMUs with auto-report disabled. */
            uart2_send_nbyte((u8 *)request_euler, sizeof(request_euler));
            last_request_ms = now;
            request_count++;
        }
        if ((uint32_t)(now - last_print_ms) >= 500U) {
            uint32_t i;
            size_t offset = 0;
            last_print_ms = now;
            first_hex[0] = '\0';
            for (i = 0; i < received_bytes && i < sizeof(first_bytes); i++) {
                offset += (size_t)snprintf(&first_hex[offset], sizeof(first_hex) - offset,
                                           "%s%02X", i ? " " : "", first_bytes[i]);
            }
            if (euler_frames == 0 || (uint32_t)(now - last_euler_ms) > 1500U) {
                snprintf(line, sizeof(line),
                         "IMU WAIT rx=%lu err=%lu FE=%lu ORE=%lu drop=%lu req=%lu first=[%s] frames=%lu euler=%lu checksum=%lu length=%lu\r\n",
                         (unsigned long)received_bytes, (unsigned long)uart_errors,
                         (unsigned long)framing_errors, (unsigned long)overrun_errors,
                         (unsigned long)ring_overflows, (unsigned long)request_count, first_hex,
                         (unsigned long)good_frames, (unsigned long)euler_frames,
                         (unsigned long)bad_checksums, (unsigned long)bad_lengths);
            } else {
                format_angle(roll, sizeof(roll), roll_cdeg);
                format_angle(pitch, sizeof(pitch), pitch_cdeg);
                format_angle(yaw, sizeof(yaw), yaw_cdeg);
                snprintf(line, sizeof(line),
                         "IMU OK roll=%s pitch=%s yaw=%s deg frames=%lu euler=%lu checksum=%lu\r\n",
                         roll, pitch, yaw, (unsigned long)good_frames,
                         (unsigned long)euler_frames, (unsigned long)bad_checksums);
            }
            uart1_send_str((u8 *)line);
        }
    }
}
