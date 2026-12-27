#include "search.h"

int search_begin(Search *s, uint32_t now) {
    imu_attitude_t imu = {0};
    int fresh = imu_uart_get(now, IMU_MAX_AGE_MS, &imu);
    /* Fail ONLY if IMU has never delivered a single Euler frame since power-on */
    if (!fresh && imu.euler_frames == 0u) return 0;
    *s = (Search){
        .start    = now,
        .frames   = imu.euler_frames,
        .last_ms  = now,
        .last     = imu.yaw_deg,
        .degrees  = 0.0f,
        .imu_live = (uint8_t)(fresh ? 1u : 0u),
    };
    return 1;
}

int search_update(Search *s, uint32_t now) {
    imu_attitude_t imu = {0};
    int fresh = imu_uart_get(now, IMU_MAX_AGE_MS, &imu);
    if (!fresh) {
        if (imu.euler_frames == 0u) return 0;
        /* Transient IMU gap during motor current surge: keep spinning with conservative
           time-based fallback instead of killing the session with IMU_ERROR! */
        uint32_t dt = now - s->last_ms;
        if (dt >= 20u) {
            float step = (float)dt * (SEARCH_FALLBACK_DPS * 0.001f);
            if (step > 5.0f) step = 5.0f;
            s->degrees += step;
            s->last_ms = now;
        }
        s->imu_live = 0u;
        return 1;
    }

    s->last_ms = now;
    if (!s->imu_live) {
        /* Resync reference yaw cleanly when live IMU resumes so delta does not jump */
        s->last = imu.yaw_deg;
        s->frames = imu.euler_frames;
        s->imu_live = 1u;
        return 1;
    }
    if (imu.euler_frames == s->frames) return 1;

    /* pose2d.c convention: left is positive, including across +/-180 (matched 1.019 yaw scale). */
    float delta = (imu.yaw_deg - s->last);
    while (delta > 180.0f) delta -= 360.0f;
    while (delta < -180.0f) delta += 360.0f;
    s->degrees += delta * 1.019f;
    s->last = imu.yaw_deg;
    s->frames = imu.euler_frames;
    return 1;
}
