#pragma once
#include "imu_uart.h"
#define SEARCH_MS             28000u
#define SEARCH_DEG            360.0f
#define IMU_MAX_AGE_MS        1500u
#define SEARCH_FALLBACK_DPS   20.0f  /* Fallback spin rate (deg/s) only while IMU packet is momentarily stale */

typedef struct {
    uint32_t start, frames, last_ms;
    float last, degrees;
    uint8_t imu_live;
} Search;

int search_begin(Search *s, uint32_t now);
int search_update(Search *s, uint32_t now);
