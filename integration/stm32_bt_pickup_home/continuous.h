#pragma once
#include "search.h"
#include "approach.h"
#include "pose2d.h"
#include "bt_cmd.h"
#include "lift.h"

#define DEPART_MM              400       /* Initial forward drive distance per round (mm) */
#define DEPART_LIMIT_MS        8000u     /* Max time allowed for 400 mm depart drive */
#define BALLS_PER_TRIP         10u       /* Return home to unload when IR counts 10 balls */
#define HOME_UNLOAD_SETTLE_MS  600u      /* Settle completely still at Home before starting lift */
#define HOME_POST_UNLOAD_MS    500u      /* Settle after lift completely finishes descending */

#define SETTLE_MS              500u
#define HOME_SETTLE_MS         380u      /* Let 2 kg counterweight chassis finish coasting completely before checking aim */
#define EMPTY_MS               500u      /* Enter 360-deg slow spin after 0.5s confirmed empty view */
#define ACQUIRE_WINDOW_MS      450u      /* Max gap between 2 consecutive frames to confirm a real ball */
#define ACQUIRE_RADIUS_PX      55        /* Max pixel shift between 2 consecutive acquisition frames */
#define SESSION_MS             1800000u  /* 30 min overall multi-round mission safety ceiling */
#define HOME_TURN_LIMIT_MS     18000u
#define HOME_DRIVE_LIMIT_MS    45000u
#define HOME_NEAR_MM           65.0f     /* Within 65 mm of Reset origin: skip drive, align heading */
#define HOME_ARRIVE_MM         50.0f     /* Tighter stop threshold around Reset origin (0,0) */
#define HOME_TURN_TOL_DEG      2.0f      /* Fine micro-trim stop threshold (+/-2.0 deg) */
#define HOME_TURN_LEAD_DEG     3.2f      /* Predictive early-brake lead for >25 deg momentum turns */
#define HOME_COAST_TOL_DEG     3.0f      /* Post-coast stationary verification tolerance (+/-3.0 deg) */
#define HOME_RE_AIM_DEG        10.0f     /* Re-aim during HOME_DRIVE if heading drifts > 10 deg (>400 mm out) */
#define SOFT_MISS_LIMIT        1u        /* Settle once on TARGET_LOST, then spin immediately if still empty */

typedef enum {
    HOME_REASON_NONE = 0,
    HOME_REASON_FULL_BIN    = 1, /* Reached 5 balls by IR counter -> auto lift unload at Home, then loop! */
    HOME_REASON_NO_BALL     = 2, /* Full 360-deg spin saw 0 balls -> unload remaining balls if any, then stop! */
    HOME_REASON_MANUAL_STOP = 3  /* Button #3 pressed -> stop in place, return to Home, then stop immediately! */
} HomeReason;

typedef enum {
    READY_KEY = 0,
    DEPART_FWD,
    LOOK,
    RUN_BALL,
    SETTLE,
    SCAN,
    VERIFY_BALL,
    HOME_PRE_TURN,
    HOME_TURN_ORIGIN,
    HOME_PRE_DRIVE,
    HOME_DRIVE,
    HOME_PRE_HEADING,
    HOME_TURN_HEADING,
    HOME_PRE_UNLOAD,
    HOME_UNLOAD_LIFT,
    HOME_POST_UNLOAD,
    HOME_DONE,
    TIME_END,
    ABORTED,
    IMU_ERROR,
    SEARCH_TIMEOUT,
    HOME_TIMEOUT
} SessionState;

typedef struct {
    SessionState state;
    HomeReason home_reason;
    uint32_t start, stopped, empty_since;
    uint32_t round_ir_base;
    unsigned completed, trips_completed, empty, soft_misses, suction_tail, verify_hits;
    /* 2-frame ball confirmation filter so 1-frame floor reflections NEVER block empty-view spin */
    Ball acquire_ball;
    uint8_t acquire_hits;
    uint32_t acquire_ms;
    Search scan;
    Approach ball;
    TargetManager target;
    /* Initial 400 mm depart forward tracking */
    uint32_t depart_start_ms, depart_lf_ms, depart_rf_ms;
    int32_t depart_base_lf, depart_base_rf, depart_last_lf, depart_last_rf;
    /* Return-to-home state */
    uint32_t home_stage_ms, home_lf_ms, home_rf_ms;
    int32_t home_base_lf, home_base_rf, home_last_lf, home_last_rf, home_plan_mm;
    float home_start_x, home_start_y, home_turn_start_h;
    uint8_t home_trim_tries, home_heading_verify;
} Continuous;

int continuous_is_active(const Continuous *s);
/* Impeller rule: ON continuously throughout all pickup/search states, OFF during HOME_* and idle/stop */
int continuous_should_run_fan(const Continuous *s);
uint32_t continuous_round_balls(const Continuous *s, uint32_t ir_total);

/* fault is IDLE only while vision_valid. frame is NULL between packets. */
Drive continuous_step(Continuous *s, uint32_t now, unsigned key_down, BtEvent bt_ev,
                      Phase fault, const VisionFrame *frame, Pose2D *pose,
                      uint32_t ir_total, LiftCtrl *lift);
