#ifndef ROBOT_IMU_UART_H
#define ROBOT_IMU_UART_H
#include <stdint.h>

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    uint32_t timestamp_ms;
    uint32_t euler_frames;
    uint8_t valid;
} imu_attitude_t;

typedef struct {
    uint32_t received_bytes;
    uint32_t uart_errors;
    uint32_t ring_overflows;
    uint32_t bad_checksums;
    uint32_t bad_lengths;
    uint32_t good_frames;
    uint32_t euler_frames;
} imu_diagnostics_t;

/* Default: USART2 TX=PA2 -> IMU RX; RX=PA3 <- IMU TX.
 * With IMU_USART1_REMAP_PB6_PB7: USART1 TX=PB6 -> IMU RX,
 * RX=PB7 <- IMU TX. Both use 115200 8N1.
 */
void imu_uart_init(void);
void imu_uart_irq_handler(void);
/* Call frequently from the main loop. now_ms must be a monotonic millisecond tick. */
void imu_uart_process(uint32_t now_ms);
/* Returns 1 only if a fresh Euler report exists. */
int imu_uart_get(uint32_t now_ms, uint32_t max_age_ms, imu_attitude_t *out);
void imu_uart_diagnostics(imu_diagnostics_t *out);
#endif
