#pragma once
#include "target_manager.h"
#include "encoder_front.h"

#define ALIGN_LIMIT_MS     6000u
/* Tight perspective trapezoidal centerline region on 320x240 QVGA (center cx = 160):
 * - Top base (y = 0):      ~6% of screen width (20 px total -> +/-10 px)
 * - Bottom base (y = 240): ~16% of screen width (52 px total -> +/-26 px)
 *   (At far ground ROI y=73 / 2.5m: +/-15 px = 9.4% width;
 *    at handoff y=197 / 0.7m:       +/-23 px = 14.4% width, ~+/-5.4 cm on floor!)
 * Outer re-alignment hysteresis during ADVANCE is 1.5x of the inner trapezoid. */
#define ALIGN_TOP_HALF_PX  10
#define ALIGN_BOT_HALF_PX  26
#define REALIGN_NUM        3
#define REALIGN_DEN        2

#define KEY_FILTER_MS      25u
#define HANDOFF_MM         700
#define FINAL_MM           1100
#define MAX_MM             4500
#define TASK_MS            30000u
#define SAMPLE_MS          20u
#define STALL_MS           1000u

static inline int align_half_band_px(uint16_t cy) {
    int y = cy > 240u ? 240 : (int)cy;
    return ALIGN_TOP_HALF_PX +
           (y * (ALIGN_BOT_HALF_PX - ALIGN_TOP_HALF_PX) + 120) / 240;
}

static inline int realign_half_band_px(uint16_t cy) {
    int band = align_half_band_px(cy);
    return (band * REALIGN_NUM + REALIGN_DEN / 2) / REALIGN_DEN;
}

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
