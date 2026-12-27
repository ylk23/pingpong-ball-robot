#pragma once
#include "vision_rx.h"

/* Motion-calibrated tracking gate for v=450 pickup with 7.7 fps (130..215 ms) OpenMV FOMO:
 * - General isotropic radius: 55 px
 * - Forward approach downward flow (dy > 0, |dx| <= 55 px): up to +140 px as ball rushes into handoff */
#define TARGET_RADIUS_PX       55
#define TARGET_APPROACH_DY_MAX 140
#define TARGET_MISS_LIMIT      3

typedef enum { TARGET_INVALID, TARGET_NONE, TARGET_LOCKED, TARGET_HOLD } TargetState;
typedef struct {
    TargetState state;
    Ball last; /* Current observation ONLY when LOCKED. */
    unsigned misses;
} TargetManager;

void target_reset(TargetManager *t);
void target_update(TargetManager *t, const VisionFrame *f);
int target_ball_continuous(Ball old_b, Ball new_b);
