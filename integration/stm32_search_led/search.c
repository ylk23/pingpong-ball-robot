#include "search.h"

int search_begin(Search *s, uint32_t now) {
    imu_attitude_t imu;
    if (!imu_uart_get(now,IMU_MAX_AGE_MS,&imu)) return 0;
    *s=(Search){.start=now,.frames=imu.euler_frames,.last=imu.yaw_deg};
    return 1;
}

int search_update(Search *s, uint32_t now) {
    imu_attitude_t imu;
    if (!imu_uart_get(now,IMU_MAX_AGE_MS,&imu)) return 0;
    if (imu.euler_frames==s->frames) return 1;
    /* pose2d.c convention: left is positive, including across +/-180. */
    float delta=imu.yaw_deg-s->last;
    while (delta>180.0f) delta-=360.0f;
    while (delta< -180.0f) delta+=360.0f;
    s->degrees+=delta;
    s->last=imu.yaw_deg;
    s->frames=imu.euler_frames;
    return 1;
}
