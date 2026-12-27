#pragma once
#include <stdint.h>
#include "imu_uart.h"
#include "encoder_front.h"

/* Empirical Z-yaw scale factor calibrated from 720-deg CCW floor loop (+15 deg physical overshoot -> ~1.019) */
#define POSE_YAW_SCALE 1.019f

typedef struct {
    float x_mm;
    float y_mm;
    float heading_deg;      /* Unwrapped relative to start heading (0.0 deg); + = left/CCW */
    float prev_heading_deg;
    float last_imu_yaw_deg;
    uint32_t last_euler_frames;
    int32_t prev_lf;
    int32_t prev_rf;
    uint8_t origin_latched; /* 1 once first valid IMU yaw latches reference */
    uint8_t driving_forward;/* 1 during straight drive for single-encoder fallback */
    uint8_t in_place_turn;  /* 1 during LEFT/RIGHT spot turns so wheel scrub never shifts (x,y) */
} Pose2D;

float pose2d_wrap180(float deg);
void pose2d_init(Pose2D *p);
/* Re-calibrate current physical location & heading as Home (0, 0, 0.0 deg) when Button #1 starts! */
void pose2d_reset_origin(Pose2D *p, uint32_t now_ms);
/* Call at >= 100 Hz from main loop so wheel motion aligns with 20 Hz IMU yaw. */
void pose2d_update(Pose2D *p, uint32_t now_ms);
