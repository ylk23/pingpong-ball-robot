#include "lift.h"
#include <string.h>

static void apply_outputs(LiftCtrl *l, uint8_t in1, uint8_t in2) {
    /* Hardware interlock: never energize both relays simultaneously */
    if (in1 && in2) {
        in1 = 0;
        in2 = 0;
    }
    l->in1 = in1;
    l->in2 = in2;
    lift_hw_write(in1, in2);
}

void lift_init(LiftCtrl *l) {
    memset(l, 0, sizeof(*l));
    apply_outputs(l, 0, 0);
}

void lift_stop(LiftCtrl *l) {
    apply_outputs(l, 0, 0);
    l->state = LIFT_ST_IDLE;
    l->next_after_deadtime = LIFT_ST_IDLE;
}

int lift_is_busy(const LiftCtrl *l) {
    return l && l->state != LIFT_ST_IDLE;
}

static void enter_via_deadtime(LiftCtrl *l, LiftState target, uint32_t dur_ms, uint32_t now_ms) {
    apply_outputs(l, 0, 0);
    l->state = LIFT_ST_DEADTIME;
    l->next_after_deadtime = target;
    l->stage_ms = now_ms;
    l->limit_ms = dur_ms;
}

void lift_jog_up(LiftCtrl *l, uint32_t now_ms) {
    uint32_t dur = LIFT_SAFE_JOG_ONLY ? LIFT_SAFE_JOG_MS : LIFT_FULL_MANUAL_MS;
    l->last_dir = 1;
    if (l->state == LIFT_ST_JOG_UP) {
        l->stage_ms = now_ms;
        l->limit_ms = dur;
        return;
    }
    enter_via_deadtime(l, LIFT_ST_JOG_UP, dur, now_ms);
}

void lift_jog_down(LiftCtrl *l, uint32_t now_ms) {
    uint32_t dur = LIFT_SAFE_JOG_ONLY ? LIFT_SAFE_JOG_MS : LIFT_FULL_MANUAL_MS;
    l->last_dir = -1;
    if (l->state == LIFT_ST_JOG_DOWN) {
        l->stage_ms = now_ms;
        l->limit_ms = dur;
        return;
    }
    enter_via_deadtime(l, LIFT_ST_JOG_DOWN, dur, now_ms);
}

void lift_btn_toggle(LiftCtrl *l, uint32_t now_ms) {
    /* If currently moving (or in 50 ms relay deadtime), pressing Button #3 ALWAYS stops immediately! */
    if (l->state != LIFT_ST_IDLE) {
        lift_stop(l);
        return;
    }
    /* When idle, alternate direction: first press -> UP, next move -> DOWN, etc. */
    if (l->last_dir <= 0) {
        l->last_dir = 1;
        enter_via_deadtime(l, LIFT_ST_JOG_UP, LIFT_FULL_MANUAL_MS, now_ms);
    } else {
        l->last_dir = -1;
        enter_via_deadtime(l, LIFT_ST_JOG_DOWN, LIFT_FULL_MANUAL_MS, now_ms);
    }
}

int lift_start_auto_cycle(LiftCtrl *l, uint32_t now_ms) {
#if LIFT_SAFE_JOG_ONLY
    (void)l;
    (void)now_ms;
    return 0; /* Blocked until limit switches are verified */
#else
    if (l->state != LIFT_ST_IDLE) return 0;
    enter_via_deadtime(l, LIFT_ST_AUTO_RISE, LIFT_RISE_TIME_MS, now_ms);
    return 1;
#endif
}

void lift_step(LiftCtrl *l, uint32_t now_ms) {
    uint32_t elapsed = (uint32_t)(now_ms - l->stage_ms);

    switch (l->state) {
    case LIFT_ST_IDLE:
        break;

    case LIFT_ST_DEADTIME:
        if (elapsed >= LIFT_DEADTIME_MS) {
            l->state = l->next_after_deadtime;
            l->stage_ms = now_ms;
            if (l->state == LIFT_ST_JOG_UP || l->state == LIFT_ST_AUTO_RISE) {
                apply_outputs(l, 1, 0);
            } else if (l->state == LIFT_ST_JOG_DOWN || l->state == LIFT_ST_AUTO_FALL) {
                apply_outputs(l, 0, 1);
            } else {
                lift_stop(l);
            }
        }
        break;

    case LIFT_ST_JOG_UP:
    case LIFT_ST_JOG_DOWN:
        if (elapsed >= l->limit_ms) {
            lift_stop(l);
        }
        break;

    case LIFT_ST_AUTO_RISE:
        if (elapsed >= LIFT_RISE_TIME_MS) {
            apply_outputs(l, 0, 0);
            l->state = LIFT_ST_AUTO_HOLD;
            l->stage_ms = now_ms;
        }
        break;

    case LIFT_ST_AUTO_HOLD:
        if (elapsed >= LIFT_HOLD_TIME_MS) {
            enter_via_deadtime(l, LIFT_ST_AUTO_FALL, LIFT_FALL_TIME_MS, now_ms);
        }
        break;

    case LIFT_ST_AUTO_FALL:
        if (elapsed >= LIFT_FALL_TIME_MS) {
            lift_stop(l);
        }
        break;

    default:
        lift_stop(l);
        break;
    }
}
