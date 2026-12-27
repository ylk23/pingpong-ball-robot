#include "pose2d.h"
#include "search.h"
#include <math.h>
#include <string.h>

#define POSE_DEG_TO_RAD 0.01745329252f
/* 80 mm wheel circumference = pi * 80 = 251.32741 mm; 4000 quadrature counts/rev */
#define POSE_MM_PER_COUNT (251.3274123f / 4000.0f)

float pose2d_wrap180(float deg) {
    while (deg > 180.0f) deg -= 360.0f;
    while (deg <= -180.0f) deg += 360.0f;
    return deg;
}

void pose2d_init(Pose2D *p) {
    encoder_front_counts_t tot;
    memset(p, 0, sizeof(*p));
    encoder_front_odom_poll(&tot);
    p->prev_lf = tot.lf_count;
    p->prev_rf = tot.rf_count;
}

void pose2d_reset_origin(Pose2D *p, uint32_t now_ms) {
    imu_attitude_t att;
    encoder_front_counts_t tot;
    if (!p) return;
    encoder_front_odom_poll(&tot);
    p->x_mm = 0.0f;
    p->y_mm = 0.0f;
    p->heading_deg = 0.0f;
    p->prev_heading_deg = 0.0f;
    p->prev_lf = tot.lf_count;
    p->prev_rf = tot.rf_count;
    if (imu_uart_get(now_ms, IMU_MAX_AGE_MS, &att)) {
        p->last_imu_yaw_deg = att.yaw_deg;
        p->last_euler_frames = att.euler_frames;
        p->origin_latched = 1u;
    }
}

void pose2d_update(Pose2D *p, uint32_t now_ms) {
    imu_attitude_t att;
    encoder_front_counts_t tot;

    if (imu_uart_get(now_ms, IMU_MAX_AGE_MS, &att)) {
        if (!p->origin_latched) {
            p->last_imu_yaw_deg = att.yaw_deg;
            p->last_euler_frames = att.euler_frames;
            p->heading_deg = 0.0f;
            p->prev_heading_deg = 0.0f;
            p->origin_latched = 1;
        } else if (att.euler_frames != p->last_euler_frames) {
            float dyaw = pose2d_wrap180(att.yaw_deg - p->last_imu_yaw_deg) * POSE_YAW_SCALE;
            p->last_imu_yaw_deg = att.yaw_deg;
            p->last_euler_frames = att.euler_frames;
            p->heading_deg += dyaw;
        }
    }

    encoder_front_odom_poll(&tot);
    int32_t dlf = tot.lf_count - p->prev_lf;
    int32_t drf = tot.rf_count - p->prev_rf;
    if (dlf != 0 || drf != 0) {
        int32_t alf = dlf < 0 ? -dlf : dlf;
        int32_t arf = drf < 0 ? -drf : drf;
        float counts_avg;
        /* During in-place skid-steer turns (opposite-sign wheel rotation or commanded LEFT/RIGHT),
           asymmetric front-wheel rubber scrub never shifts (x_mm, y_mm). */
        if (p->in_place_turn || (dlf > 0 && drf < 0) || (dlf < 0 && drf > 0)) {
            counts_avg = 0.0f;
        } else if (p->driving_forward && alf >= 12 && arf == 0) {
            counts_avg = (float)dlf;
        } else if (p->driving_forward && arf >= 12 && alf == 0) {
            counts_avg = (float)drf;
        } else if (!p->driving_forward && (alf == 0 || arf == 0)) {
            counts_avg = 0.0f;
        } else {
            counts_avg = 0.5f * (float)(dlf + drf);
        }
        float ds_mm = counts_avg * POSE_MM_PER_COUNT;
        float mid_rad = 0.5f * (p->prev_heading_deg + p->heading_deg) * POSE_DEG_TO_RAD;
        p->x_mm += ds_mm * cosf(mid_rad);
        p->y_mm += ds_mm * sinf(mid_rad);
        p->prev_lf = tot.lf_count;
        p->prev_rf = tot.rf_count;
    }
    p->prev_heading_deg = p->heading_deg;
}
