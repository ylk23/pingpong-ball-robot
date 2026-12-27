#pragma once
#include <stdint.h>

/* 0 = Limit switches verified! Enables full automatic rise(22s)->hold(10s)->fall(27s) unload cycle at Home. */
#define LIFT_SAFE_JOG_ONLY      0
#define LIFT_SAFE_JOG_MS        1500u

#define LIFT_DEADTIME_MS        50u
#define LIFT_RISE_TIME_MS       22000u
#define LIFT_HOLD_TIME_MS       10000u
#define LIFT_FALL_TIME_MS       27000u
#define LIFT_FULL_MANUAL_MS     30000u

typedef enum {
    LIFT_ST_IDLE = 0,
    LIFT_ST_DEADTIME,     /* Non-blocking 50 ms both-LOW relay deadtime before energizing */
    LIFT_ST_JOG_UP,
    LIFT_ST_JOG_DOWN,
    LIFT_ST_AUTO_RISE,
    LIFT_ST_AUTO_HOLD,
    LIFT_ST_AUTO_FALL
} LiftState;

typedef struct {
    LiftState state;
    LiftState next_after_deadtime;
    uint32_t stage_ms;
    uint32_t limit_ms;
    uint8_t in1;          /* PA5 (S6-SA6): UP */
    uint8_t in2;          /* PA4 (S5-SA5): DOWN */
    int8_t last_dir;      /* 0=none, +1=UP, -1=DOWN for Button #3 UP->STOP->DOWN->STOP cycle */
} LiftCtrl;

void lift_hw_init(void);
/* NEVER sets both high: hardware layer enforces !(in1 && in2). */
void lift_hw_write(uint8_t in1, uint8_t in2);

void lift_init(LiftCtrl *l);
void lift_stop(LiftCtrl *l);
int  lift_is_busy(const LiftCtrl *l);
void lift_jog_up(LiftCtrl *l, uint32_t now_ms);
void lift_jog_down(LiftCtrl *l, uint32_t now_ms);
/* Button #3 4-step cycle: UP -> immediate STOP -> DOWN -> immediate STOP */
void lift_btn_toggle(LiftCtrl *l, uint32_t now_ms);
/* Full rise(22s) -> hold(10s) -> fall(27s) unload cycle */
int  lift_start_auto_cycle(LiftCtrl *l, uint32_t now_ms);
void lift_step(LiftCtrl *l, uint32_t now_ms);
