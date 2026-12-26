#pragma once
#include "search.h"
#include "approach.h"

#define SETTLE_MS 500u
#define EMPTY_MS 2000u
#define ACTION_LIMIT 5u
#define SESSION_MS 120000u

typedef enum { READY_KEY, LOOK, RUN_BALL, SETTLE, EMPTY_END, COUNT_END,
               TIME_END, ABORTED, SCAN, VERIFY_BALL, IMU_ERROR, SEARCH_TIMEOUT } SessionState;
typedef struct {
    SessionState state;
    uint32_t start, stopped, empty_since;
    unsigned completed, empty;
    Search scan;
    Approach ball;
    TargetManager target;
} Continuous;

/* fault is IDLE only while vision_valid. frame is NULL between packets. */
Drive continuous_step(Continuous *s, uint32_t now, unsigned down, Phase fault,
                      const VisionFrame *frame);

