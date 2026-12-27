#include "continuous.h"
#include "range.h"
#include <math.h>
#include <stddef.h>

#define RAD_TO_DEG 57.2957795f
#define HOME_IMU_GRACE_MS 5000u

int continuous_is_active(const Continuous *s) {
    switch (s->state) {
    case DEPART_FWD:
    case LOOK:
    case RUN_BALL:
    case SETTLE:
    case SCAN:
    case VERIFY_BALL:
    case HOME_PRE_TURN:
    case HOME_TURN_ORIGIN:
    case HOME_PRE_DRIVE:
    case HOME_DRIVE:
    case HOME_PRE_HEADING:
    case HOME_TURN_HEADING:
    case HOME_PRE_UNLOAD:
    case HOME_UNLOAD_LIFT:
    case HOME_POST_UNLOAD:
        return 1;
    default:
        return 0;
    }
}

int continuous_should_run_fan(const Continuous *s) {
    switch (s->state) {
    case DEPART_FWD:
    case LOOK:
    case RUN_BALL:
    case SETTLE:
    case SCAN:
    case VERIFY_BALL:
        return 1;
    default:
        return 0;
    }
}

uint32_t continuous_round_balls(const Continuous *s, uint32_t ir_total) {
    return (uint32_t)(ir_total - s->round_ir_base);
}

static int is_home_state(SessionState st) {
    return st >= HOME_PRE_TURN && st <= HOME_POST_UNLOAD;
}

static int is_manual_override_event(BtEvent ev) {
    return (ev >= BT_EVENT_MANUAL_FWD && ev <= BT_EVENT_MANUAL_STRAFE_R) ||
           ev == BT_EVENT_LIFT_AUTO;
}

static Drive finish(Continuous *s, SessionState end, Phase reason, uint32_t now, LiftCtrl *lift) {
    if (lift) lift_stop(lift);
    s->state = end;
    s->suction_tail = 0;
    s->acquire_hits = 0;
    s->ball.phase = reason;
    s->ball.key_state = 0;
    s->ball.edge = now;
    target_reset(&s->target);
    return STOP;
}

static void enter_look(Continuous *s, uint32_t now) {
    target_reset(&s->target);
    s->ball = (Approach){0};
    s->acquire_hits = 0;
    s->empty = 1;
    s->empty_since = now;
    s->state = LOOK;
}

static void begin_pickup_round(Continuous *s, uint32_t now, const Pose2D *pose, uint32_t ir_total) {
    s->state = DEPART_FWD;
    s->home_reason = HOME_REASON_NONE;
    s->round_ir_base = ir_total;
    s->empty = 0;
    s->soft_misses = 0;
    s->suction_tail = 0;
    s->verify_hits = 0;
    s->acquire_hits = 0;
    s->ball = (Approach){0};
    target_reset(&s->target);
    s->depart_start_ms = s->depart_lf_ms = s->depart_rf_ms = now;
    s->depart_base_lf = s->depart_last_lf = pose->prev_lf;
    s->depart_base_rf = s->depart_last_rf = pose->prev_rf;
}

static void start_home(Continuous *s, HomeReason reason, uint32_t now) {
    s->state = HOME_PRE_TURN;
    s->home_reason = reason;
    s->suction_tail = 0;
    s->acquire_hits = 0;
    s->home_trim_tries = 0;
    s->home_heading_verify = 0;
    s->stopped = now;
    s->home_stage_ms = now;
    s->ball.phase = IDLE;
    target_reset(&s->target);
}

/* Unwind ~180-deg home turns opposite to accumulated unwrapped yaw (+360 SCAN - 180 - 180 = 0 net deg!) */
static Drive choose_home_turn_dir(float err_deg, float unwrapped_heading_deg) {
    if (fabsf(err_deg) >= 150.0f) {
        if (unwrapped_heading_deg > 90.0f) return RIGHT;
        if (unwrapped_heading_deg < -90.0f) return LEFT;
    }
    return err_deg > 0.0f ? LEFT : RIGHT;
}

static VisionFrame sanitize_ground_frame(const VisionFrame *in) {
    VisionFrame out = *in;
    unsigned keep = 0;
    unsigned cap = (unsigned)(sizeof(in->balls) / sizeof(in->balls[0]));
    for (unsigned i = 0; i < in->count && i < cap; ++i) {
        float d = range_mm(in->balls[i].cy);
        if (d >= 480.0f && d <= 3000.0f) {
            out.balls[keep++] = in->balls[i];
        }
    }
    out.count = (uint8_t)keep;
    return out;
}

static Ball pick_closest_ball(const VisionFrame *f) {
    Ball best = f->balls[0];
    for (unsigned i = 1; i < f->count; ++i) {
        if (f->balls[i].cy > best.cy) best = f->balls[i];
    }
    return best;
}

static int acquire_same_ball(Ball a, Ball b) {
    int dx = (int)b.cx - (int)a.cx;
    int dy = (int)b.cy - (int)a.cy;
    return a.color == b.color &&
           (dx * dx + dy * dy) <= (ACQUIRE_RADIUS_PX * ACQUIRE_RADIUS_PX);
}

static int confirm_ball_2frame(Continuous *s, const VisionFrame *f, uint32_t now) {
    if (!f || !f->count) {
        s->acquire_hits = 0;
        return 0;
    }
    Ball best = pick_closest_ball(f);
    if (s->acquire_hits > 0 &&
        (uint32_t)(now - s->acquire_ms) <= ACQUIRE_WINDOW_MS &&
        acquire_same_ball(s->acquire_ball, best)) {
        s->acquire_ball = best;
        s->acquire_ms = now;
        s->acquire_hits = 0;
        return 1;
    }
    s->acquire_ball = best;
    s->acquire_ms = now;
    s->acquire_hits = 1;
    return 0;
}

Drive continuous_step(Continuous *s, uint32_t now, unsigned key_down, BtEvent bt_ev,
                      Phase fault, const VisionFrame *raw_frame, Pose2D *pose,
                      uint32_t ir_total, LiftCtrl *lift) {
    Approach *a = &s->ball;
    imu_attitude_t imu = {0};
    VisionFrame clean_frame;
    const VisionFrame *frame = NULL;

    if (raw_frame && (raw_frame->status & 1)) {
        clean_frame = sanitize_ground_frame(raw_frame);
        frame = &clean_frame;
    }

    if (!continuous_is_active(s)) {
        if (is_manual_override_event(bt_ev)) {
            return STOP;
        }
        if (bt_ev == BT_EVENT_GO_HOME) {
            if (!pose || !pose->origin_latched || !imu_uart_get(now, HOME_IMU_GRACE_MS, &imu)) {
                return finish(s, IMU_ERROR, IDLE, now, lift);
            }
            if (lift) lift_stop(lift);
            *s = (Continuous){.start = now, .round_ir_base = ir_total};
            start_home(s, HOME_REASON_MANUAL_STOP, now);
            return STOP;
        }

        int want_start = (bt_ev == BT_EVENT_START);
        /* Keep local KEY1 release-to-start debounce working alongside Bluetooth Button #1 */
        approach_step(a, now, key_down, fault, NULL);
        if (a->phase == WAIT_FRAME) want_start = 1;

        if (want_start) {
            if (fault != IDLE) {
                a->phase = fault;
                return STOP;
            }
            if (!pose || !pose->origin_latched || !imu_uart_get(now, IMU_MAX_AGE_MS, &imu)) {
                return finish(s, IMU_ERROR, IDLE, now, lift);
            }
            if (lift) lift_stop(lift);
            /* Re-calibrate current physical pose as Home (0, 0, 0.0 deg) on Button #1 start! */
            pose2d_reset_origin(pose, now);
            *s = (Continuous){.start = now};
            begin_pickup_round(s, now, pose, ir_total);
            return FORWARD;
        }
        return STOP;
    }

    /* Pressing any manual D-pad key or Button #4 mid-mission immediately terminates auto mode! */
    if (is_manual_override_event(bt_ev)) {
        return finish(s, READY_KEY, IDLE, now, (bt_ev == BT_EVENT_LIFT_AUTO) ? NULL : lift);
    }
    /* Immediate emergency stop via Bluetooth Button #2 ($ZYBZ!), standalone $TZ!/$STOP!, or KEY1 */
    if (bt_ev == BT_EVENT_STOP || key_down) {
        return finish(s, ABORTED, KEY_STOP, now, lift);
    }
    /* Button #3: stop in place immediately, return to Home (0,0,0 deg), and stop completely */
    if (bt_ev == BT_EVENT_GO_HOME) {
        if (!pose || !pose->origin_latched) {
            return finish(s, IMU_ERROR, IDLE, now, lift);
        }
        if (lift) lift_stop(lift);
        start_home(s, HOME_REASON_MANUAL_STOP, now);
        return STOP;
    }
    if (now - s->start >= SESSION_MS) {
        return finish(s, TIME_END, IDLE, now, lift);
    }

    uint32_t round_balls = continuous_round_balls(s, ir_total);

    /* ---- Return-to-Home + Initial Heading Restoration + Full Automatic Lift Unload ----
       STRICT LOCK: Vision frames are completely ignored and impeller fan is STRICTLY OFF
       throughout all HOME_* states; ball pickup is 100% forbidden while returning home! */
    if (is_home_state(s->state)) {
        frame = NULL;
        if (s->state == HOME_PRE_UNLOAD) {
            if (now - s->stopped < HOME_UNLOAD_SETTLE_MS) return STOP;
            if (!lift || !lift_start_auto_cycle(lift, now)) {
                return finish(s, ABORTED, TASK_TIMEOUT, now, lift);
            }
            s->state = HOME_UNLOAD_LIFT;
            s->home_stage_ms = now;
            return STOP;
        }

        if (s->state == HOME_UNLOAD_LIFT) {
            if (lift_is_busy(lift)) return STOP;
            s->state = HOME_POST_UNLOAD;
            s->stopped = now;
            return STOP;
        }

        if (s->state == HOME_POST_UNLOAD) {
            if (now - s->stopped < HOME_POST_UNLOAD_MS) return STOP;
            ++s->trips_completed;
            if (s->home_reason == HOME_REASON_FULL_BIN) {
                if (!pose || !pose->origin_latched || !imu_uart_get(now, HOME_IMU_GRACE_MS, &imu)) {
                    return finish(s, IMU_ERROR, IDLE, now, lift);
                }
                if (fault != IDLE) return finish(s, ABORTED, fault, now, lift);
                begin_pickup_round(s, now, pose, ir_total);
                return FORWARD;
            }
            return finish(s, HOME_DONE, DONE, now, lift);
        }

        if (!pose || !pose->origin_latched || !imu_uart_get(now, HOME_IMU_GRACE_MS, &imu)) {
            return finish(s, IMU_ERROR, IDLE, now, lift);
        }

        if (s->state == HOME_PRE_TURN) {
            if (now - s->stopped < HOME_SETTLE_MS) return STOP;
            float dist = sqrtf(pose->x_mm * pose->x_mm + pose->y_mm * pose->y_mm);
            s->home_stage_ms = now;
            s->home_trim_tries = 0;
            s->home_turn_start_h = pose->heading_deg;
            if (dist <= HOME_NEAR_MM) {
                s->home_heading_verify = 0;
                s->state = HOME_TURN_HEADING;
            } else {
                s->state = HOME_TURN_ORIGIN;
            }
        }

        if (s->state == HOME_TURN_ORIGIN) {
            if (now - s->home_stage_ms >= HOME_TURN_LIMIT_MS) {
                return finish(s, HOME_TIMEOUT, ALIGN_TIMEOUT, now, lift);
            }
            float dist = sqrtf(pose->x_mm * pose->x_mm + pose->y_mm * pose->y_mm);
            if (dist <= HOME_NEAR_MM) {
                s->home_trim_tries = 0;
                s->home_heading_verify = 0;
                s->state = HOME_PRE_HEADING;
                s->stopped = now;
                return STOP;
            }
            float aim_deg = atan2f(-pose->y_mm, -pose->x_mm) * RAD_TO_DEG;
            float err_deg = pose2d_wrap180(aim_deg - pose->heading_deg);
            float swept = fabsf(pose->heading_deg - s->home_turn_start_h);
            float stop_tol = (swept >= 25.0f) ? HOME_TURN_LEAD_DEG : HOME_TURN_TOL_DEG;
            if (fabsf(err_deg) <= stop_tol) {
                s->state = HOME_PRE_DRIVE;
                s->stopped = now;
                return STOP;
            }
            return choose_home_turn_dir(err_deg, pose->heading_deg);
        }

        if (s->state == HOME_PRE_DRIVE) {
            if (now - s->stopped < HOME_SETTLE_MS) return STOP;
            float dist = sqrtf(pose->x_mm * pose->x_mm + pose->y_mm * pose->y_mm);
            if (dist <= HOME_ARRIVE_MM) {
                s->home_trim_tries = 0;
                s->home_heading_verify = 0;
                s->state = HOME_PRE_HEADING;
                s->stopped = now;
                return STOP;
            }
            float aim_deg = atan2f(-pose->y_mm, -pose->x_mm) * RAD_TO_DEG;
            float err_deg = pose2d_wrap180(aim_deg - pose->heading_deg);
            if (fabsf(err_deg) > HOME_COAST_TOL_DEG && s->home_trim_tries < 2u) {
                ++s->home_trim_tries;
                s->home_stage_ms = now;
                s->home_turn_start_h = pose->heading_deg;
                s->state = HOME_TURN_ORIGIN;
                return choose_home_turn_dir(err_deg, pose->heading_deg);
            }
            s->home_trim_tries = 0;
            s->home_start_x = pose->x_mm;
            s->home_start_y = pose->y_mm;
            s->home_plan_mm = (int32_t)(dist + 0.5f);
            s->home_base_lf = s->home_last_lf = pose->prev_lf;
            s->home_base_rf = s->home_last_rf = pose->prev_rf;
            s->home_lf_ms = s->home_rf_ms = now;
            s->home_stage_ms = now;
            s->state = HOME_DRIVE;
            return FORWARD;
        }

        if (s->state == HOME_DRIVE) {
            if (now - s->home_stage_ms >= HOME_DRIVE_LIMIT_MS) {
                return finish(s, HOME_TIMEOUT, TASK_TIMEOUT, now, lift);
            }
            if (pose->prev_lf != s->home_last_lf) {
                s->home_last_lf = pose->prev_lf;
                s->home_lf_ms = now;
            }
            if (pose->prev_rf != s->home_last_rf) {
                s->home_last_rf = pose->prev_rf;
                s->home_rf_ms = now;
            }
            int32_t dlf = pose->prev_lf - s->home_base_lf;
            int32_t drf = pose->prev_rf - s->home_base_rf;
            int32_t driven_mm = mean_x_mm(dlf, drf);
            float rem_mm = sqrtf(pose->x_mm * pose->x_mm + pose->y_mm * pose->y_mm);
            float dot = pose->x_mm * s->home_start_x + pose->y_mm * s->home_start_y;
            if (rem_mm <= HOME_ARRIVE_MM || driven_mm >= s->home_plan_mm || dot <= 0.0f) {
                s->home_trim_tries = 0;
                s->home_heading_verify = 0;
                s->state = HOME_PRE_HEADING;
                s->stopped = now;
                return STOP;
            }
            if (now - s->home_lf_ms >= STALL_MS && now - s->home_rf_ms >= STALL_MS) {
                if (rem_mm <= 350.0f) {
                    s->home_trim_tries = 0;
                    s->home_heading_verify = 0;
                    s->state = HOME_PRE_HEADING;
                    s->stopped = now;
                    return STOP;
                }
                return finish(s, ABORTED, STALL, now, lift);
            }
            if (rem_mm > 400.0f) {
                float aim_deg = atan2f(-pose->y_mm, -pose->x_mm) * RAD_TO_DEG;
                float herr = fabsf(pose2d_wrap180(aim_deg - pose->heading_deg));
                if (herr > HOME_RE_AIM_DEG) {
                    s->state = HOME_PRE_TURN;
                    s->stopped = now;
                    return STOP;
                }
            }
            return FORWARD;
        }

        if (s->state == HOME_PRE_HEADING) {
            if (now - s->stopped < HOME_SETTLE_MS) return STOP;
            if (s->home_heading_verify) {
                float err0 = pose2d_wrap180(0.0f - pose->heading_deg);
                if (fabsf(err0) <= HOME_COAST_TOL_DEG || s->home_trim_tries >= 2u) {
                    s->home_heading_verify = 0;
                    s->home_trim_tries = 0;
                    if (s->home_reason == HOME_REASON_MANUAL_STOP) {
                        return finish(s, HOME_DONE, DONE, now, lift);
                    }
                    if (s->home_reason == HOME_REASON_FULL_BIN || round_balls > 0u) {
                        s->state = HOME_PRE_UNLOAD;
                        s->stopped = now;
                        s->ball.phase = IDLE;
                        return STOP;
                    }
                    return finish(s, HOME_DONE, DONE, now, lift);
                }
                ++s->home_trim_tries;
                s->home_heading_verify = 0;
            }
            s->home_stage_ms = now;
            s->home_turn_start_h = pose->heading_deg;
            s->state = HOME_TURN_HEADING;
        }

        if (s->state == HOME_TURN_HEADING) {
            if (now - s->home_stage_ms >= HOME_TURN_LIMIT_MS) {
                return finish(s, HOME_TIMEOUT, ALIGN_TIMEOUT, now, lift);
            }
            float err0 = pose2d_wrap180(0.0f - pose->heading_deg);
            float swept0 = fabsf(pose->heading_deg - s->home_turn_start_h);
            float stop_tol0 = (swept0 >= 25.0f) ? HOME_TURN_LEAD_DEG : HOME_TURN_TOL_DEG;
            if (fabsf(err0) <= stop_tol0) {
                s->home_heading_verify = 1u;
                s->state = HOME_PRE_HEADING;
                s->stopped = now;
                return STOP;
            }
            return choose_home_turn_dir(err0, pose->heading_deg);
        }
        return STOP;
    }

    /* ---- Immediate 5-Ball Full-Bin Return-to-Home Trigger Across ALL Pickup States ---- */
    if (round_balls >= BALLS_PER_TRIP) {
        start_home(s, HOME_REASON_FULL_BIN, now);
        return STOP;
    }

    /* ---- Depart Forward + Vision Ball Pickup + 360-deg IMU Search ---- */
    if (!pose) return finish(s, IMU_ERROR, IDLE, now, lift);
    if (fault == VISION_TIMEOUT) {
        return finish(s, ABORTED, VISION_TIMEOUT, now, lift);
    }

    if (s->state == DEPART_FWD) {
        if (pose->prev_lf != s->depart_last_lf) {
            s->depart_last_lf = pose->prev_lf;
            s->depart_lf_ms = now;
        }
        if (pose->prev_rf != s->depart_last_rf) {
            s->depart_last_rf = pose->prev_rf;
            s->depart_rf_ms = now;
        }
        int32_t dlf = pose->prev_lf - s->depart_base_lf;
        int32_t drf = pose->prev_rf - s->depart_base_rf;

        if (frame && confirm_ball_2frame(s, frame, now)) {
            target_reset(&s->target);
            *a = (Approach){.phase = WAIT_FRAME, .start = now, .turn_start = now};
            s->empty = 0;
            s->state = RUN_BALL;
        } else if (mean_x_mm(dlf, drf) >= DEPART_MM ||
                   (now - s->depart_start_ms >= DEPART_LIMIT_MS) ||
                   (now - s->depart_lf_ms >= STALL_MS && now - s->depart_rf_ms >= STALL_MS)) {
            enter_look(s, now);
            return STOP;
        } else {
            return FORWARD;
        }
    }

    if (s->state == SETTLE) {
        if (now - s->stopped >= SETTLE_MS) {
            s->suction_tail = 0;
            enter_look(s, now);
        }
        return STOP;
    }

    if (s->state == SCAN || s->state == VERIFY_BALL) {
        if (now - s->scan.start >= SEARCH_MS) {
            start_home(s, HOME_REASON_NO_BALL, now);
            return STOP;
        }
        if (!search_update(&s->scan, now)) return finish(s, IMU_ERROR, IDLE, now, lift);
        if (s->state == SCAN && frame && frame->count) {
            s->state = VERIFY_BALL;
            s->verify_hits = 0;
            s->stopped = now;
            return STOP;
        }
        if (s->state == VERIFY_BALL) {
            if (now - s->stopped < SETTLE_MS || !frame) return STOP;
            if (frame->count) {
                if (++s->verify_hits >= 2u) {
                    s->verify_hits = 0;
                    s->acquire_hits = 0;
                    s->empty = 0;
                    target_reset(&s->target);
                    *a = (Approach){.phase = WAIT_FRAME, .start = now, .turn_start = now};
                    s->state = RUN_BALL;
                } else {
                    return STOP;
                }
            } else {
                s->verify_hits = 0;
                s->state = SCAN;
            }
        }
        if (s->state == SCAN) {
            if (fabsf(s->scan.degrees) >= SEARCH_DEG) {
                start_home(s, HOME_REASON_NO_BALL, now);
                return STOP;
            }
            return LEFT;
        }
    }

    if (s->state == LOOK) {
        if (!s->empty) {
            s->empty = 1;
            s->empty_since = now;
        }
        if (frame) {
            if (confirm_ball_2frame(s, frame, now)) {
                s->empty = 0;
                target_reset(&s->target);
                *a = (Approach){.phase = WAIT_FRAME, .start = now, .turn_start = now};
                s->state = RUN_BALL;
            }
        } else if (s->acquire_hits > 0 && (uint32_t)(now - s->acquire_ms) > ACQUIRE_WINDOW_MS) {
            s->acquire_hits = 0;
        }

        if (s->state == LOOK) {
            if (s->acquire_hits == 0 && (uint32_t)(now - s->empty_since) >= EMPTY_MS) {
                if (!search_begin(&s->scan, now)) return finish(s, IMU_ERROR, IDLE, now, lift);
                s->state = SCAN;
                return LEFT;
            }
            return STOP;
        }
    }

    Phase pre_phase = a->phase;
    if (frame) target_update(&s->target, frame);
    Drive drive = approach_step(a, now, 0, IDLE, frame ? &s->target : NULL);
    if (a->phase == DONE) {
        ++s->completed;
        s->soft_misses = 0;
        s->suction_tail = 1;
        s->state = SETTLE;
        s->stopped = now;
        return STOP;
    }
    if (a->phase == TARGET_LOST) {
        if (++s->soft_misses <= SOFT_MISS_LIMIT) {
            s->suction_tail = 0;
            s->state = SETTLE;
            s->stopped = now;
            return STOP;
        }
        s->soft_misses = 0;
        s->suction_tail = 0;
        target_reset(&s->target);
        *a = (Approach){0};
        if (!search_begin(&s->scan, now)) return finish(s, IMU_ERROR, IDLE, now, lift);
        s->state = SCAN;
        return LEFT;
    }
    if (a->phase == ALIGN_TIMEOUT || a->phase == DIST_LIMIT || a->phase == TASK_TIMEOUT) {
        s->soft_misses = 0;
        s->suction_tail = 0;
        target_reset(&s->target);
        *a = (Approach){0};
        if (!search_begin(&s->scan, now)) return finish(s, IMU_ERROR, IDLE, now, lift);
        s->state = SCAN;
        return LEFT;
    }
    if (a->phase == STALL || a->phase == ENCODER_ERROR || a->phase == INVALID_FRAME) {
        s->soft_misses = 0;
        s->suction_tail = (pre_phase == FINAL_RUN) ? 1u : 0u;
        s->state = SETTLE;
        s->stopped = now;
        return STOP;
    }
    if (a->phase < WAIT_FRAME || a->phase > FINAL_RUN) {
        return finish(s, ABORTED, a->phase, now, lift);
    }
    return drive;
}
