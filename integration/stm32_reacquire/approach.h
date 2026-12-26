#pragma once
#include "target_manager.h"
#include "encoder_front.h"

#define ALIGN_LIMIT_MS 6000u
#define ALIGN_BAND_PX 15
#define KEY_FILTER_MS 25u
#define REALIGN_PX 30
#define HANDOFF_MM 700
#define FINAL_MM 1100
#define MAX_MM 2000
#define TASK_MS 30000u
#define SAMPLE_MS 20u
#define STALL_MS 300u

typedef enum { STOP, LEFT, RIGHT, FORWARD } Drive;
typedef enum { IDLE, WAIT_FRAME, TURN_LEFT, TURN_RIGHT, ADVANCE, FINAL_RUN,
               DONE, KEY_STOP, RX_ERROR, INVALID_FRAME, VISION_TIMEOUT,
               TASK_TIMEOUT, ALIGN_TIMEOUT, TARGET_LOST, ENCODER_ERROR,
               STALL, DIST_LIMIT } Phase;
typedef struct {
    Phase phase;
    uint32_t start, turn_start, edge, sample, lf_ms, rf_ms;
    unsigned key_state, down, tracked, turning, verify;
    Ball last;
    int32_t lf, rf, mm, base_lf, base_rf, final_mm;
} Approach;

/* Zero initialize. fresh is non-null only for accepted frames. */
Drive approach_step(Approach *a, uint32_t now, unsigned down, Phase fault,
                    const TargetManager *fresh);


