#include "imu_uart.h"

static imu_attitude_t latest;
void yaw_at(uint32_t now, float yaw) {
    latest.valid=1;
    latest.timestamp_ms=now;
    latest.yaw_deg=yaw;
    latest.euler_frames++;
}
int imu_uart_get(uint32_t now,uint32_t age,imu_attitude_t *out) {
    *out=latest;
    return latest.valid && now-latest.timestamp_ms<=age;
}
