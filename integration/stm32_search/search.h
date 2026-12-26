#pragma once
#include "imu_uart.h"
#define SEARCH_MS 25000u
#define SEARCH_DEG 360.0f
#define IMU_MAX_AGE_MS 500u

typedef struct {
    uint32_t start, frames;
    float last, degrees;
} Search;

int search_begin(Search *s, uint32_t now);
int search_update(Search *s, uint32_t now);
