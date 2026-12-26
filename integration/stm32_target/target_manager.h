#pragma once
#include "vision_rx.h"

/* Provisional stationary test settings, not motion calibration. */
#define TARGET_RADIUS_PX 30
#define TARGET_MISS_LIMIT 3

typedef enum { TARGET_INVALID, TARGET_NONE, TARGET_LOCKED, TARGET_HOLD } TargetState;
typedef struct {
    TargetState state;
    Ball last; /* Current observation ONLY when LOCKED. */
    unsigned misses;
} TargetManager;

/* Reset on transport error or timeout. Zero initialization is equivalent. */
void target_reset(TargetManager *t);
/* Call once per accepted vision_feed frame, including exception frames. */
void target_update(TargetManager *t, const VisionFrame *f);
