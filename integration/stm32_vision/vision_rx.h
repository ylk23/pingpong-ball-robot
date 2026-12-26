#pragma once
#include <stdint.h>

#define VISION_MAX 10
#define VISION_TIMEOUT_MS 200u

typedef struct {
    uint16_t cx, cy;
    uint8_t color;
} Ball;

typedef struct {
    uint16_t seq;
    uint8_t status, count;
    Ball balls[VISION_MAX];
} VisionFrame;

/* Zero-initialize once. Feed in order from one context only. */
typedef struct {
    uint8_t buf[9 + 5 * VISION_MAX];
    unsigned used;
    uint32_t last_ms;
    uint16_t last_seq;
    uint8_t have_seq, valid;
} VisionRx;

/* 1 for a new checked frame (including errors), 0 otherwise.
   Use only balls[0..count-1], and only while vision_valid() is true. */
int vision_feed(VisionRx *, uint8_t byte, uint32_t ms, VisionFrame *);
int vision_valid(const VisionRx *, uint32_t ms);
