#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "continuous.h"
#include "pose2d.h"
#include "bt_cmd.h"
#include "status_led.h"
#include "fan.h"
#include "lift.h"
#include "ir_counter.h"
#include "motor.h"

void yaw_at(uint32_t now, float yaw);

static uint8_t mock_fan_pin = 0, mock_lift_in1 = 0, mock_lift_in2 = 0;
void fan_hw_write(uint8_t high) { mock_fan_pin = high; }
void lift_hw_write(uint8_t in1, uint8_t in2) {
    assert(!(in1 && in2)); /* Never energize both relays! */
    mock_lift_in1 = in1;
    mock_lift_in2 = in2;
}

/* Mock encoder hardware counters for host testing */
static int32_t mock_lf_total = 0, mock_rf_total = 0;
static int32_t sync_lf_base = 0, sync_rf_base = 0;

void encoder_front_sync(void) {
    sync_lf_base = mock_lf_total;
    sync_rf_base = mock_rf_total;
}

int encoder_front_sample(encoder_front_counts_t *delta) {
    delta->lf_count = mock_lf_total - sync_lf_base;
    delta->rf_count = mock_rf_total - sync_rf_base;
    sync_lf_base = mock_lf_total;
    sync_rf_base = mock_rf_total;
    return 1;
}

void encoder_front_odom_poll(encoder_front_counts_t *total) {
    total->lf_count = mock_lf_total;
    total->rf_count = mock_rf_total;
}

static BtEvent feed_str(BtCmd *bt, const char *s, uint32_t now) {
    BtEvent last = BT_EVENT_NONE;
    for (const char *p = s; *p; ++p) {
        BtEvent ev = bt_cmd_feed(bt, (uint8_t)*p, now);
        if (ev != BT_EVENT_NONE) last = ev;
    }
    return last;
}

static void test_bluetooth_buttons_and_btn3_fan_and_lift(void) {
    BtCmd bt;
    LiftCtrl l;
    FanCtrl f;
    bt_cmd_init(&bt);
    lift_init(&l);
    fan_init(&f);

    assert(feed_str(&bt, "$XJBZ!", 1000) == BT_EVENT_START);
    assert(feed_str(&bt, "$TZ!", 1120) == BT_EVENT_RELEASE_IGNORED);
    assert(feed_str(&bt, "$TZ!", 1620) == BT_EVENT_STOP);
    assert(feed_str(&bt, "$ZYBZ!", 2000) == BT_EVENT_STOP);
    assert(feed_str(&bt, "$TZ!", 2150) == BT_EVENT_RELEASE_IGNORED);

    /* Button #3 ($LIFT_BTN!, $HOME!, BTN3) now triggers BT_EVENT_GO_HOME (fan toggle cleared!),
       ignoring automatic finger-release $TZ! */
    assert(feed_str(&bt, "$LIFT_BTN!", 2400) == BT_EVENT_GO_HOME);
    assert(feed_str(&bt, "$TZ!", 2480) == BT_EVENT_RELEASE_IGNORED);
    assert(feed_str(&bt, "$HOME!", 2800) == BT_EVENT_GO_HOME);
    assert(feed_str(&bt, "$TZ!", 2880) == BT_EVENT_RELEASE_IGNORED);
    assert(feed_str(&bt, "BTN3", 3200) == BT_EVENT_GO_HOME);

    /* Button #4 ($LIFT!, $BTN4!, BTN4, $4!) triggers full Rise(22s)->Hold(10s)->Fall(27s) auto lift cycle,
       suppressing automatic finger-release $TZ! */
    assert(feed_str(&bt, "$LIFT!", 3400) == BT_EVENT_LIFT_AUTO);
    assert(feed_str(&bt, "$TZ!", 3460) == BT_EVENT_RELEASE_IGNORED);
    assert(feed_str(&bt, "$BTN4!", 3750) == BT_EVENT_LIFT_AUTO);
    assert(feed_str(&bt, "$TZ!", 3800) == BT_EVENT_RELEASE_IGNORED);
    assert(feed_str(&bt, "BTN4", 4120) == BT_EVENT_LIFT_AUTO);

    /* Original Car Bluetooth D-Pad Manual Movement ($QJ!/$HT!/$ZZ!/$YZ!/$ZPY!/$YPY!):
       MUST NOT suppress finger-release $TZ! so lifting finger stops immediately! */
    assert(feed_str(&bt, "$QJ!", 4300) == BT_EVENT_MANUAL_FWD);
    assert(feed_str(&bt, "$TZ!", 4350) == BT_EVENT_STOP);
    assert(feed_str(&bt, "$HT!", 4400) == BT_EVENT_MANUAL_BACK);
    assert(feed_str(&bt, "$TZ!", 4450) == BT_EVENT_STOP);
    assert(feed_str(&bt, "$ZZ!", 4500) == BT_EVENT_MANUAL_LEFT);
    assert(feed_str(&bt, "$TZ!", 4550) == BT_EVENT_STOP);
    assert(feed_str(&bt, "$YZ!", 4560) == BT_EVENT_MANUAL_RIGHT);
    assert(feed_str(&bt, "$TZ!", 4580) == BT_EVENT_STOP);
    assert(feed_str(&bt, "$ZPY!", 4585) == BT_EVENT_MANUAL_STRAFE_L);
    assert(feed_str(&bt, "$YPY!", 4590) == BT_EVENT_MANUAL_STRAFE_R);
    assert(feed_str(&bt, "$TZ!", 4595) == BT_EVENT_STOP);

    /* Default fan duty is now 20% (4 ms HIGH / 16 ms LOW after gentle 50 ms @ 40% soft-start), live-tunable down to 5% via $FAN-! / $FAN+! */
    assert(f.duty_pct == 20);
    fan_set(&f, 1, 3600);
    assert(fan_step(&f, 3607) == 1); /* Inside 50 ms @ 40% soft-start: 7 ms < 8 ms -> HIGH */
    assert(fan_step(&f, 3608) == 0); /* Inside 50 ms @ 40% soft-start: 8 ms >= 8 ms -> LOW (never blasts 100%!) */
    assert(fan_step(&f, 3703) == 1); /* Steady 20%: 3 ms < 4 ms -> HIGH */
    assert(fan_step(&f, 3704) == 0); /* Steady 20%: 4 ms >= 4 ms -> LOW (20% duty!) */
    assert(feed_str(&bt, "$FAN-!", 4950) == BT_EVENT_FAN_DUTY_DOWN);
    assert(feed_str(&bt, "$TZ!", 4990) == BT_EVENT_RELEASE_IGNORED);
    fan_set_duty(&f, f.duty_pct - 5);
    assert(f.duty_pct == 15);
    assert(fan_step(&f, 5002) == 1); /* 2 ms < 3 ms -> HIGH */
    assert(fan_step(&f, 5003) == 0); /* 3 ms >= 3 ms -> LOW (15% duty!) */
    fan_set_duty(&f, 5);
    assert(f.duty_pct == 5);
    assert(fan_step(&f, 5020) == 1); /* 0 ms < 1 ms -> HIGH */
    assert(fan_step(&f, 5021) == 0); /* 1 ms >= 1 ms -> LOW (5% min duty!) */
    assert(feed_str(&bt, "$FAN+!", 5300) == BT_EVENT_FAN_DUTY_UP);
    fan_set(&f, 0, 5350);

    /* $LIFT_TOGGLE! retains 4-step manual lift cycle: UP -> STOP -> DOWN -> STOP */
    assert(feed_str(&bt, "$LIFT_TOGGLE!", 5700) == BT_EVENT_LIFT_TOGGLE);
    lift_btn_toggle(&l, 5700);
    assert(feed_str(&bt, "$TZ!", 5780) == BT_EVENT_RELEASE_IGNORED);
    lift_step(&l, 5755);
    assert(l.state == LIFT_ST_JOG_UP && mock_lift_in1 == 1 && mock_lift_in2 == 0);

    assert(feed_str(&bt, "$LIFT_TOGGLE!", 6100) == BT_EVENT_LIFT_TOGGLE);
    lift_btn_toggle(&l, 6100);
    assert(l.state == LIFT_ST_IDLE && mock_lift_in1 == 0 && mock_lift_in2 == 0);

    assert(feed_str(&bt, "$LIFT_TOGGLE!", 7000) == BT_EVENT_LIFT_TOGGLE);
    lift_btn_toggle(&l, 7000);
    lift_step(&l, 7055);
    assert(l.state == LIFT_ST_JOG_DOWN && mock_lift_in1 == 0 && mock_lift_in2 == 1);

    assert(feed_str(&bt, "$LIFT_TOGGLE!", 8000) == BT_EVENT_LIFT_TOGGLE);
    lift_btn_toggle(&l, 8000);
    assert(l.state == LIFT_ST_IDLE && mock_lift_in1 == 0 && mock_lift_in2 == 0);
}

static void drive_return_home_to_pre_unload(Continuous *s, Pose2D *pose, LiftCtrl *lift,
                                            uint32_t *pt, float reset_imu_yaw,
                                            float *p_cur_rel_h, Drive *pd,
                                            uint32_t ir_total, SessionState target_end) {
    int guard = 0;
    while (s->state != target_end && guard++ < 4000) {
        *pt += 20;
        if (*pd == LEFT) {
            *p_cur_rel_h += 1.5f;
        } else if (*pd == RIGHT) {
            *p_cur_rel_h -= 1.5f;
        } else if (*pd == FORWARD) {
            mock_lf_total += 320;
            mock_rf_total += 320;
        }
        yaw_at(*pt, pose2d_wrap180(reset_imu_yaw + *p_cur_rel_h));
        pose2d_update(pose, *pt);
        lift_step(lift, *pt);
        /* Wave a centered ball right in front of the camera during Return-to-Home:
           MUST be 100% ignored (NEVER enter LOOK/RUN_BALL/SCAN and NEVER turn on fan)! */
        VisionFrame tempting_ball = {.seq = (uint16_t)(*pt & 0xFFFFu), .status = 1, .count = 1,
                                     .balls = {{.cx = 160, .cy = 205, .color = 1}}};
        *pd = continuous_step(s, *pt, 0, BT_EVENT_NONE, IDLE, &tempting_ball, pose, ir_total, lift);
        assert(s->state != LOOK && s->state != RUN_BALL && s->state != SCAN);
        assert(continuous_should_run_fan(s) == 0);
        /* Lift MUST remain OFF while robot is still driving/turning toward Home! */
        assert(!lift_is_busy(lift) && mock_lift_in1 == 0 && mock_lift_in2 == 0);
    }
    assert(s->state == target_end && *pd == STOP);
}

static void run_and_verify_full_lift_unload(Continuous *s, Pose2D *pose, LiftCtrl *lift,
                                            uint32_t *pt, float reset_imu_yaw, float cur_rel_h,
                                            const VisionFrame *empty_f, uint32_t ir_total,
                                            SessionState expected_after, Drive expected_drive_after) {
    assert(s->state == HOME_PRE_UNLOAD);
    int saw_rise = 0, saw_hold = 0, saw_fall = 0;
    Drive d = STOP;
    int guard = 0;

    /* Step in 100 ms ticks across the ~60s (600ms settle + 22s rise + 10s hold + 27s fall + 500ms post) cycle */
    while ((s->state == HOME_PRE_UNLOAD || s->state == HOME_UNLOAD_LIFT || s->state == HOME_POST_UNLOAD) &&
           guard++ < 1000) {
        *pt += 100;
        yaw_at(*pt, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
        pose2d_update(pose, *pt);
        lift_step(lift, *pt);
        d = continuous_step(s, *pt, 0, BT_EVENT_NONE, IDLE, empty_f, pose, ir_total, lift);

        if (s->state == HOME_PRE_UNLOAD || s->state == HOME_UNLOAD_LIFT || s->state == HOME_POST_UNLOAD) {
            /* Robot wheels AND impeller fan MUST stay 100% OFF while lift is unloading or descending! */
            assert(d == STOP);
            assert(continuous_should_run_fan(s) == 0);
        }
        if (lift->state == LIFT_ST_AUTO_RISE && mock_lift_in1 == 1 && mock_lift_in2 == 0) saw_rise = 1;
        if (lift->state == LIFT_ST_AUTO_HOLD && mock_lift_in1 == 0 && mock_lift_in2 == 0) saw_hold = 1;
        if (lift->state == LIFT_ST_AUTO_FALL && mock_lift_in1 == 0 && mock_lift_in2 == 1) saw_fall = 1;
    }

    /* Verify all 3 lift phases ran in order AND lift is 100% completely descended & OFF before moving on! */
    assert(saw_rise && saw_hold && saw_fall);
    assert(!lift_is_busy(lift) && mock_lift_in1 == 0 && mock_lift_in2 == 0);
    assert(s->state == expected_after && d == expected_drive_after);
    assert(continuous_should_run_fan(s) == (expected_after == DEPART_FWD ? 1 : 0));
}

static void test_multi_round_5ball_full_lift_unload_and_final_stop(void) {
    Continuous s = {0};
    Pose2D pose;
    LiftCtrl lift;
    BtCmd bt;
    bt_cmd_init(&bt);
    lift_init(&lift);
    mock_lf_total = mock_rf_total = 0;
    uint32_t mock_ir = 0;

    uint32_t t = 100;
    float reset_imu_yaw = 37.0f;
    float cur_rel_h = 0.0f;
    yaw_at(t, reset_imu_yaw);
    pose2d_init(&pose);
    pose2d_update(&pose, t);

    /* ---- ROUND 1: Button #1 -> Depart 400mm -> Pick 5 balls -> Return Home -> Auto Lift Unload -> Depart Round 2 ONLY AFTER lift completely descends! ---- */
    VisionFrame empty_f = {.seq = 1, .status = 1, .count = 0};
    assert(continuous_should_run_fan(&s) == 0); /* Idle before start -> fan OFF */
    Drive d = continuous_step(&s, t, 0, feed_str(&bt, "$XJBZ!", t), IDLE, &empty_f, &pose, mock_ir, &lift);
    assert(s.state == DEPART_FWD && d == FORWARD && continuous_should_run_fan(&s) == 1); /* Pickup started -> fan ON continuously! */

    cur_rel_h = 30.0f;
    for (unsigned b = 0; b < BALLS_PER_TRIP; ++b) {
        VisionFrame ball_f1 = {.seq = (uint16_t)(10 + b * 10), .status = 1, .count = 1,
                               .balls = {{.cx = 160, .cy = 205, .color = 1}}};
        VisionFrame ball_f2 = {.seq = (uint16_t)(11 + b * 10), .status = 1, .count = 1,
                               .balls = {{.cx = 160, .cy = 208, .color = 1}}};
        t += 40;
        if (s.state == DEPART_FWD) {
            mock_lf_total += 800;
            mock_rf_total += 800;
        }
        yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &ball_f1, &pose, mock_ir, &lift);
        t += 40;
        yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &ball_f2, &pose, mock_ir, &lift);
        assert(s.state == RUN_BALL && d == FORWARD && continuous_should_run_fan(&s) == 1);

        while (s.state == RUN_BALL) {
            t += 20;
            mock_lf_total += 800;
            mock_rf_total += 800;
            yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
            pose2d_update(&pose, t);
            d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, mock_ir, &lift);
        }
        assert(s.state == SETTLE && continuous_should_run_fan(&s) == 1);
        ++mock_ir;

        t += SETTLE_MS + 10;
        yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, mock_ir, &lift);
        if (b + 1u < BALLS_PER_TRIP) {
            assert(s.state == LOOK && continuous_should_run_fan(&s) == 1); /* Stays ON during LOOK! */
        } else {
            assert(s.state == HOME_PRE_TURN && s.home_reason == HOME_REASON_FULL_BIN);
            assert(continuous_should_run_fan(&s) == 0); /* Turns OFF immediately entering HOME! */
        }
    }

    /* Return to (0, 0, 0 deg) -> enters HOME_PRE_UNLOAD */
    drive_return_home_to_pre_unload(&s, &pose, &lift, &t, reset_imu_yaw, &cur_rel_h, &d, mock_ir, HOME_PRE_UNLOAD);

    /* Run full ~60s lift unload (rise 22s -> hold 10s -> fall 27s) -> ONLY AFTER full descent enters DEPART_FWD! */
    run_and_verify_full_lift_unload(&s, &pose, &lift, &t, reset_imu_yaw, cur_rel_h, &empty_f,
                                    mock_ir, DEPART_FWD, FORWARD);
    assert(s.trips_completed == 1 && continuous_round_balls(&s, mock_ir) == 0);

    /* ---- ROUND 2: Depart full 400 mm -> Pick 2 balls -> 360-deg spin empty -> Return Home -> Auto Lift Unload last 2 balls -> HOME_DONE! ---- */
    while (s.state == DEPART_FWD) {
        t += 20;
        mock_lf_total += 400;
        mock_rf_total += 400;
        yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, mock_ir, &lift);
    }
    assert(s.state == LOOK && d == STOP);

    cur_rel_h = -25.0f;
    for (unsigned b = 0; b < 2; ++b) {
        VisionFrame ball_f1 = {.seq = (uint16_t)(200 + b * 10), .status = 1, .count = 1,
                               .balls = {{.cx = 160, .cy = 205, .color = 1}}};
        VisionFrame ball_f2 = {.seq = (uint16_t)(201 + b * 10), .status = 1, .count = 1,
                               .balls = {{.cx = 160, .cy = 207, .color = 1}}};
        t += 40;
        yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &ball_f1, &pose, mock_ir, &lift);
        t += 40;
        yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &ball_f2, &pose, mock_ir, &lift);
        assert(s.state == RUN_BALL && continuous_should_run_fan(&s) == 1);

        while (s.state == RUN_BALL) {
            t += 20;
            mock_lf_total += 800;
            mock_rf_total += 800;
            yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
            pose2d_update(&pose, t);
            d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, mock_ir, &lift);
        }
        ++mock_ir;
        t += SETTLE_MS + 10;
        yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, mock_ir, &lift);
        assert(s.state == LOOK && continuous_should_run_fan(&s) == 1);
    }

    t += 50;
    yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
    pose2d_update(&pose, t);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, mock_ir, &lift);
    t += EMPTY_MS + 20;
    yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
    pose2d_update(&pose, t);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, mock_ir, &lift);
    assert(s.state == SCAN && d == LEFT && continuous_should_run_fan(&s) == 1); /* Stays ON during SCAN! */

    while (s.state == SCAN) {
        t += 100;
        cur_rel_h += 15.0f;
        yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, mock_ir, &lift);
    }
    assert(s.state == HOME_PRE_TURN && s.home_reason == HOME_REASON_NO_BALL && continuous_should_run_fan(&s) == 0);

    /* Final Return-to-Home with 2 remaining balls -> unloads them, waits until completely down, then HOME_DONE! */
    drive_return_home_to_pre_unload(&s, &pose, &lift, &t, reset_imu_yaw, &cur_rel_h, &d, mock_ir, HOME_PRE_UNLOAD);
    run_and_verify_full_lift_unload(&s, &pose, &lift, &t, reset_imu_yaw, cur_rel_h, &empty_f,
                                    mock_ir, HOME_DONE, STOP);
    assert(s.trips_completed == 2 && !continuous_is_active(&s));
    printf("PASS: total_ir=%lu unload_trips=%u final_pos=(%.1f, %.1f) mm\n",
           (unsigned long)mock_ir, s.trips_completed, pose.x_mm, pose.y_mm);
}

static void test_emergency_stop_cuts_lift_during_unload(void) {
    Continuous s = {0};
    Pose2D pose;
    LiftCtrl lift;
    BtCmd bt;
    bt_cmd_init(&bt);
    lift_init(&lift);
    mock_lf_total = mock_rf_total = 0;

    uint32_t t = 100;
    yaw_at(t, 0.0f);
    pose2d_init(&pose);
    pose2d_update(&pose, t);

    VisionFrame empty_f = {.seq = 1, .status = 1, .count = 0};
    continuous_step(&s, t, 0, feed_str(&bt, "$XJBZ!", t), IDLE, &empty_f, &pose, 0, &lift);

    /* Simulate 10 balls counted near origin -> immediate home -> pre_unload -> lift rising */
    t += 50;
    yaw_at(t, 0.0f);
    pose2d_update(&pose, t);
    continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, BALLS_PER_TRIP, &lift);
    assert(s.state == HOME_PRE_TURN);

    for (int i = 0; i < 30; ++i) {
        t += 100;
        yaw_at(t, 0.0f);
        pose2d_update(&pose, t);
        lift_step(&lift, t);
        continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, BALLS_PER_TRIP, &lift);
    }
    assert(s.state == HOME_UNLOAD_LIFT && lift.state == LIFT_ST_AUTO_RISE && mock_lift_in1 == 1);

    /* Emergency stop ($ZYBZ!) mid-rise MUST immediately stop lift relays and abort! */
    t += 50;
    Drive d = continuous_step(&s, t, 0, feed_str(&bt, "$ZYBZ!", t), IDLE, &empty_f, &pose, BALLS_PER_TRIP, &lift);
    assert(s.state == ABORTED && d == STOP);
    assert(!lift_is_busy(&lift) && mock_lift_in1 == 0 && mock_lift_in2 == 0);
}

static void test_btn3_stop_in_place_return_home_and_stop(void) {
    Continuous s = {0};
    Pose2D pose;
    LiftCtrl lift;
    BtCmd bt;
    bt_cmd_init(&bt);
    lift_init(&lift);
    mock_lf_total = mock_rf_total = 0;

    uint32_t t = 100;
    float reset_imu_yaw = -20.0f;
    float cur_rel_h = 0.0f;
    yaw_at(t, reset_imu_yaw);
    pose2d_init(&pose);
    pose2d_update(&pose, t);

    VisionFrame empty_f = {.seq = 1, .status = 1, .count = 0};
    Drive d = continuous_step(&s, t, 0, feed_str(&bt, "$XJBZ!", t), IDLE, &empty_f, &pose, 0, &lift);
    assert(s.state == DEPART_FWD && d == FORWARD);

    /* Drive out to ~(1200, 700) mm while chasing a ball (RUN_BALL, fan ON, 2 balls in bin) */
    cur_rel_h = 30.0f;
    VisionFrame ball_f1 = {.seq = 5, .status = 1, .count = 1,
                           .balls = {{.cx = 160, .cy = 205, .color = 1}}};
    VisionFrame ball_f2 = {.seq = 6, .status = 1, .count = 1,
                           .balls = {{.cx = 160, .cy = 208, .color = 1}}};
    t += 40;
    mock_lf_total += 800;
    mock_rf_total += 800;
    yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
    pose2d_update(&pose, t);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &ball_f1, &pose, 2, &lift);
    t += 40;
    mock_lf_total += 400;
    mock_rf_total += 400;
    yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
    pose2d_update(&pose, t);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &ball_f2, &pose, 2, &lift);
    assert(s.state == RUN_BALL && d == FORWARD && continuous_should_run_fan(&s) == 1);

    for (int i = 0; i < 12; ++i) {
        t += 20;
        mock_lf_total += 1000;
        mock_rf_total += 1000;
        yaw_at(t, pose2d_wrap180(reset_imu_yaw + cur_rel_h));
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, 2, &lift);
    }
    assert(s.state == RUN_BALL && pose.x_mm > 600.0f);

    /* Press Button #3 mid-run -> MUST immediately stop in place, cut fan, return to (0,0,0 deg), and STOP (no lift)! */
    t += 30;
    BtEvent ev3 = feed_str(&bt, "$LIFT_BTN!", t);
    assert(ev3 == BT_EVENT_GO_HOME);
    d = continuous_step(&s, t, 0, ev3, IDLE, NULL, &pose, 2, &lift);
    assert(s.state == HOME_PRE_TURN && s.home_reason == HOME_REASON_MANUAL_STOP && d == STOP);
    assert(continuous_should_run_fan(&s) == 0);

    /* Finger release $TZ! 80 ms later does NOT abort return-to-home */
    t += 80;
    d = continuous_step(&s, t, 0, feed_str(&bt, "$TZ!", t), IDLE, NULL, &pose, 2, &lift);
    assert(s.state == HOME_PRE_TURN && d == STOP);

    /* Navigate all the way back to (0,0,0 deg) -> MUST finish directly in HOME_DONE with 0 lift activity! */
    drive_return_home_to_pre_unload(&s, &pose, &lift, &t, reset_imu_yaw, &cur_rel_h, &d, 2, HOME_DONE);
    assert(!continuous_is_active(&s) && !lift_is_busy(&lift));
    assert(sqrtf(pose.x_mm * pose.x_mm + pose.y_mm * pose.y_mm) <= 80.0f);
    assert(fabsf(pose2d_wrap180(pose.heading_deg)) <= HOME_COAST_TOL_DEG);
}

static void test_max_speed_spin_and_trapezoid_centerline(void) {
    char cmd[MOTOR_BUFFER];

    /* 1. Balanced forward speed v=450 (P1950/P1950/P1950/P1050) */
    motor_frame(cmd, FORWARD);
    assert(!strcmp(cmd, "{#007P1950T0000!#009P1950T0000!#006P1950T0000!#008P1050T0000!}"));

    /* 2. Reliable slow spin speed for 2 kg weighted chassis (132 -> 1368 / 1632) + 148 breakaway kick */
    motor_frame(cmd, LEFT);
    assert(!strcmp(cmd, "{#007P1368T0000!#009P1632T0000!#006P1368T0000!#008P1368T0000!}"));
    motor_frame(cmd, RIGHT);
    assert(!strcmp(cmd, "{#007P1632T0000!#009P1368T0000!#006P1632T0000!#008P1632T0000!}"));
    motor_frame_turn_pwm(cmd, LEFT, TURN_KICK_SPEED);
    assert(!strcmp(cmd, "{#007P1352T0000!#009P1648T0000!#006P1352T0000!#008P1352T0000!}"));

    /* 3. Tight trapezoid geometry: ~6% top (y=0 -> +/-10 px) to ~16% bottom (y=240 -> +/-26 px) */
    assert(align_half_band_px(0) == 10);
    assert(align_half_band_px(240) == 26);
    assert(align_half_band_px(80) < 20 && align_half_band_px(215) > 20);

    /* Same horizontal offset cx=180 (ex=+20 px):
       - Far ball (cy=80, half_band=15 px): outside narrow upper trapezoid -> TURN_RIGHT
       - Near ball (cy=215, half_band=24 px): inside lower trapezoid -> straight FORWARD! */
    Approach a_far = {.phase = WAIT_FRAME, .start = 100, .turn_start = 100};
    TargetManager tm_far = {0};
    VisionFrame vf_far = {.seq = 1, .status = 1, .count = 1,
                          .balls = {{.cx = 180, .cy = 80, .color = 1}}};
    target_update(&tm_far, &vf_far);
    assert(approach_step(&a_far, 120, 0, IDLE, &tm_far) == RIGHT);

    Approach a_near = {.phase = WAIT_FRAME, .start = 100, .turn_start = 100};
    TargetManager tm_near = {0};
    VisionFrame vf_near = {.seq = 2, .status = 1, .count = 1,
                           .balls = {{.cx = 180, .cy = 215, .color = 1}}};
    target_update(&tm_near, &vf_near);
    assert(approach_step(&a_near, 120, 0, IDLE, &tm_near) == FORWARD);
}

static void test_fomo_row4_and_high_noise_never_block_empty_spin(void) {
    Continuous s = {0};
    Pose2D pose;
    LiftCtrl lift;
    BtCmd bt;
    bt_cmd_init(&bt);
    lift_init(&lift);
    mock_lf_total = mock_rf_total = 0;

    uint32_t t = 100;
    yaw_at(t, 0.0f);
    pose2d_init(&pose);
    pose2d_update(&pose, t);

    VisionFrame empty_f = {.seq = 1, .status = 1, .count = 0};
    Drive d = continuous_step(&s, t, 0, feed_str(&bt, "$XJBZ!", t), IDLE, &empty_f, &pose, 0, &lift);
    assert(s.state == DEPART_FWD && d == FORWARD);

    /* Finish 400 mm depart with no balls */
    while (s.state == DEPART_FWD) {
        t += 20;
        mock_lf_total += 400;
        mock_rf_total += 400;
        yaw_at(t, 0.0f);
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, 0, &lift);
    }
    assert(s.state == LOOK && d == STOP);

    /* High background noise at cy=30 (outside ground range) MUST be ignored (treated as empty), NOT abort! */
    VisionFrame wall_noise = {.seq = 2, .status = 1, .count = 1,
                              .balls = {{.cx = 160, .cy = 30, .color = 1}}};
    t += 40;
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &wall_noise, &pose, 0, &lift);
    assert(s.state == LOOK && s.empty == 1 && d == STOP);

    /* After EMPTY_MS (800 ms), MUST cleanly enter SCAN (LEFT spin)! */
    t += EMPTY_MS + 20;
    yaw_at(t, 0.0f);
    pose2d_update(&pose, t);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &wall_noise, &pose, 0, &lift);
    assert(s.state == SCAN && d == LEFT);

    /* During SCAN, FOMO row-4 far ball at cy=72 (d=2560 mm) MUST be accepted after 2-frame stationary verify! */
    VisionFrame row4_ball = {.seq = 3, .status = 1, .count = 1,
                             .balls = {{.cx = 160, .cy = 72, .color = 1}}};
    t += 60;
    yaw_at(t, 5.0f);
    pose2d_update(&pose, t);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &row4_ball, &pose, 0, &lift);
    assert(s.state == VERIFY_BALL && d == STOP);
    t += SETTLE_MS + 20;
    yaw_at(t, 5.0f);
    pose2d_update(&pose, t);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &row4_ball, &pose, 0, &lift);
    assert(s.state == VERIFY_BALL && d == STOP); /* Frame 1 of 2 verified */
    row4_ball.seq = 4;
    t += 60;
    yaw_at(t, 5.0f);
    pose2d_update(&pose, t);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &row4_ball, &pose, 0, &lift);
    assert(s.state == RUN_BALL && d == FORWARD); /* Frame 2 of 2 confirmed -> RUN_BALL! */
}

static void test_empty_court_single_encoder_and_reverse_imu_spin_home(void) {
    Continuous s = {0};
    Pose2D pose;
    LiftCtrl lift;
    BtCmd bt;
    bt_cmd_init(&bt);
    lift_init(&lift);
    mock_lf_total = mock_rf_total = 0;

    uint32_t t = 100;
    float cur_yaw = 10.0f;
    yaw_at(t, cur_yaw);
    pose2d_init(&pose);
    pose2d_update(&pose, t);

    VisionFrame empty_f = {.seq = 1, .status = 1, .count = 0};
    Drive d = continuous_step(&s, t, 0, feed_str(&bt, "$XJBZ!", t), IDLE, &empty_f, &pose, 0, &lift);
    assert(s.state == DEPART_FWD && d == FORWARD);
    pose.driving_forward = 1;

    /* Simulate right-front encoder wire loose (mock_rf_total stays 0!) + 230 ms camera exposure frame gaps!
       Robot MUST still complete 400 mm depart, enter LOOK -> 360-deg SCAN -> Return-to-Home -> HOME_DONE! */
    while (s.state == DEPART_FWD) {
        t += 50;
        mock_lf_total += 800; /* ONLY left encoder increments! */
        yaw_at(t, cur_yaw);
        pose2d_update(&pose, t);
        const VisionFrame *vf = ((t % 250u) == 0u) ? &empty_f : NULL; /* 250 ms frame spacing (> old 200 ms!) */
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, vf, &pose, 0, &lift);
        pose.driving_forward = (d == FORWARD) ? 1u : 0u;
    }
    assert(s.state == LOOK && d == STOP && pose.x_mm >= 380.0f);

    /* Wait EMPTY_MS with 0 balls -> MUST enter SCAN (LEFT) */
    t += 50;
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, 0, &lift);
    assert(s.state == LOOK && s.empty == 1);
    t += EMPTY_MS + 30;
    yaw_at(t, cur_yaw);
    pose2d_update(&pose, t);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, 0, &lift);
    assert(s.state == SCAN && d == LEFT);

    /* Spin 360 deg (even if single encoder ticks during spin, x_mm/y_mm must NOT drift!) */
    float x_before_spin = pose.x_mm;
    while (s.state == SCAN) {
        t += 100;
        cur_yaw += 18.0f;
        mock_lf_total -= 120; /* LF spinning backward during LEFT turn while RF is 0 */
        yaw_at(t, pose2d_wrap180(cur_yaw));
        pose.driving_forward = 0;
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, 0, &lift);
    }
    assert(fabsf(pose.x_mm - x_before_spin) < 1.0f);
    assert(s.state == HOME_PRE_TURN && s.home_reason == HOME_REASON_NO_BALL);

    /* Return all the way Home with only 1 working encoder -> HOME_DONE! */
    int guard = 0;
    while (s.state != HOME_DONE && guard++ < 4000) {
        t += 20;
        if (d == LEFT) cur_yaw += 1.5f;
        else if (d == RIGHT) cur_yaw -= 1.5f;
        else if (d == FORWARD) mock_lf_total += 320;
        pose.driving_forward = (d == FORWARD) ? 1u : 0u;
        yaw_at(t, pose2d_wrap180(cur_yaw));
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, 0, &lift);
    }
    assert(s.state == HOME_DONE && d == STOP);
    assert(sqrtf(pose.x_mm * pose.x_mm + pose.y_mm * pose.y_mm) <= 80.0f);
}

static void test_all_empty_view_spin_culprits_fixed(void) {
    Continuous s = {0};
    Pose2D pose;
    LiftCtrl lift;
    BtCmd bt;
    bt_cmd_init(&bt);
    lift_init(&lift);
    mock_lf_total = mock_rf_total = 0;

    uint32_t t = 100;
    float cur_yaw = 0.0f;
    yaw_at(t, cur_yaw);
    pose2d_init(&pose);
    pose2d_update(&pose, t);

    VisionFrame empty_f = {.seq = 1, .status = 1, .count = 0};
    Drive d = continuous_step(&s, t, 0, feed_str(&bt, "$XJBZ!", t), IDLE, &empty_f, &pose, 0, &lift);
    assert(s.state == DEPART_FWD && d == FORWARD);

    /* 1. Depart blocked by front barrier (STALL after 1000 ms) -> MUST enter LOOK -> SCAN, NOT ABORTED! */
    for (int i = 0; i < 22; ++i) {
        t += 50;
        yaw_at(t, cur_yaw);
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, 0, &lift);
    }
    assert(s.state == LOOK && d == STOP);

    /* 2. 1-frame floor reflection blips in LOOK MUST NEVER enter RUN_BALL or reset empty_since (fan stays continuously ON during pickup)! */
    VisionFrame ghost1 = {.seq = 2, .status = 1, .count = 1, .balls = {{.cx = 40, .cy = 140, .color = 1}}};
    t += 150;
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &ghost1, &pose, 0, &lift);
    assert(s.state == LOOK && d == STOP && continuous_should_run_fan(&s) == 1);

    empty_f.seq = 3;
    t += 130;
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, 0, &lift);
    assert(s.state == LOOK && s.acquire_hits == 0);

    /* Even with NULL frame at EMPTY_MS (500 ms) AND a transient 2000 ms IMU age spike, MUST enter SCAN (LEFT)! */
    t += 2000; /* Note: no yaw_at() call -> IMU sample is > 1500 ms stale! */
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, 0, &lift);
    assert(s.state == SCAN && d == LEFT);

    /* Advance fallback spin for 400 ms while IMU is stale, then resume live IMU without jump! */
    for (int i = 0; i < 4; ++i) {
        t += 100;
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, 0, &lift);
        assert(s.state == SCAN && d == LEFT);
    }
    assert(s.scan.degrees >= 7.0f && s.scan.degrees <= 10.0f);
    cur_yaw = 15.0f;
    t += 50;
    yaw_at(t, cur_yaw);
    pose2d_update(&pose, t);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, 0, &lift);
    assert(s.state == SCAN && d == LEFT && s.scan.imu_live == 1u);

    /* 3. Lock onto an off-center far ball (2.3 m, cy=77, cx=90 -> TURN_LEFT sets a->turning=1),
          then ball vanishes! MUST NOT freeze 6000 ms in WAIT_FRAME; MUST exit in 3 empty frames! */
    VisionFrame far_off = {.seq = 10, .status = 1, .count = 1, .balls = {{.cx = 90, .cy = 77, .color = 1}}};
    t += 50;
    yaw_at(t, cur_yaw);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &far_off, &pose, 0, &lift);
    assert(s.state == VERIFY_BALL && d == STOP);
    t += SETTLE_MS + 20;
    yaw_at(t, cur_yaw);
    far_off.seq = 11;
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &far_off, &pose, 0, &lift);
    t += 60;
    yaw_at(t, cur_yaw);
    far_off.seq = 12;
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &far_off, &pose, 0, &lift);
    assert(s.state == RUN_BALL && d == LEFT && s.ball.turning == 1u);

    /* Ball disappears (3 empty frames = ~360 ms) -> MUST hit TARGET_LOST -> SETTLE immediately (NOT 6000 ms freeze!) */
    for (int k = 0; k < 3; ++k) {
        t += 120;
        empty_f.seq = (uint16_t)(20 + k);
        yaw_at(t, cur_yaw);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &empty_f, &pose, 0, &lift);
    }
    assert(s.state == SETTLE && d == STOP && continuous_should_run_fan(&s) == 1);
    t += SETTLE_MS + 10;
    yaw_at(t, cur_yaw);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, 0, &lift);
    assert(s.state == LOOK);

    /* 4. Far centered ball at 2.3 m (cy=77 -> ADVANCE 1650 mm + FINAL_RUN 1100 mm = 2750 mm > old 2000 mm MAX_MM!)
          MUST complete DONE -> SETTLE -> LOOK -> SCAN, NEVER abort with DIST_LIMIT! */
    VisionFrame far_c1 = {.seq = 30, .status = 1, .count = 1, .balls = {{.cx = 160, .cy = 77, .color = 2}}};
    VisionFrame far_c2 = {.seq = 31, .status = 1, .count = 1, .balls = {{.cx = 160, .cy = 79, .color = 2}}};
    t += 50;
    yaw_at(t, cur_yaw);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &far_c1, &pose, 0, &lift);
    t += 50;
    yaw_at(t, cur_yaw);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &far_c2, &pose, 0, &lift);
    assert(s.state == RUN_BALL && d == FORWARD);

    /* Drive 1650 mm during ADVANCE down to handoff cy=200 (<700 mm) */
    for (int step = 0; step < 22; ++step) {
        t += 40;
        mock_lf_total += 1200; /* ~75 mm per step -> 1650 mm total in ADVANCE */
        mock_rf_total += 1200;
        yaw_at(t, cur_yaw);
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, 0, &lift);
        assert(s.state == RUN_BALL && d == FORWARD);
    }
    VisionFrame handoff_f = {.seq = 40, .status = 1, .count = 1, .balls = {{.cx = 160, .cy = 202, .color = 2}}};
    t += 40;
    yaw_at(t, cur_yaw);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &handoff_f, &pose, 0, &lift);
    assert(s.state == RUN_BALL && s.ball.phase == FINAL_RUN && d == FORWARD);

    /* Drive full 1100 mm FINAL_RUN (cumulative a->mm = 2750 mm > old 2000 mm!) */
    while (s.state == RUN_BALL) {
        t += 30;
        mock_lf_total += 1200;
        mock_rf_total += 1200;
        yaw_at(t, cur_yaw);
        pose2d_update(&pose, t);
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, 0, &lift);
    }
    assert(s.state == SETTLE && s.completed == 1 && s.ball.mm >= 2600);

    /* Settle finishes -> LOOK -> EMPTY_MS -> MUST enter SCAN (LEFT spin)! */
    t += SETTLE_MS + 10;
    yaw_at(t, cur_yaw);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, 1, &lift);
    assert(s.state == LOOK);
    t += EMPTY_MS + 10;
    yaw_at(t, cur_yaw);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, NULL, &pose, 1, &lift);
    assert(s.state == SCAN && d == LEFT);
}

static void test_return_home_unwind_scrub_rejection_and_coast_trim(void) {
    Continuous s = {0};
    Pose2D pose;
    LiftCtrl lift;
    BtCmd bt;
    bt_cmd_init(&bt);
    lift_init(&lift);
    mock_lf_total = mock_rf_total = 0;

    uint32_t t = 100;
    /* Simulate real physical chassis with:
       - IMU raw yaw under-reading true physical rotation by 1/1.019 (~-1.86%, i.e. -13.4 deg per 720 deg!)
       - Heavy 2 kg counterweight rotational braking coast (+7.5 deg coast after turn -> STOP)
       - 45% asymmetric front-wheel scrub during in-place turns (dlf=-100 vs drf=+145) */
    float phys_x = 0.0f, phys_y = 0.0f, phys_heading = 0.0f, raw_imu_yaw = 0.0f;
    float angular_vel_dps = 0.0f;

    yaw_at(t, raw_imu_yaw);
    pose2d_init(&pose);
    pose2d_update(&pose, t);

    VisionFrame empty_f = {.seq = 1, .status = 1, .count = 0};
    Drive d = continuous_step(&s, t, 0, feed_str(&bt, "$XJBZ!", t), IDLE, &empty_f, &pose, 0, &lift);

    /* Drive out ~1800 mm along +X (depart + 1 ball pickup), then empty 360 SCAN -> Return Home! */
    int sent_ball = 0;
    int saw_right_unwind = 0;
    int guard = 0;
    while (s.state != HOME_DONE && s.state != HOME_PRE_UNLOAD && guard++ < 5000) {
        t += 40; /* 40 ms physics step */
        if (d == FORWARD) {
            angular_vel_dps *= 0.4f;
            float ds = 26.0f; /* ~650 mm/s */
            int32_t counts = (int32_t)(ds / (251.3274123f / 4000.0f) + 0.5f);
            mock_lf_total += counts;
            mock_rf_total += counts;
            phys_x += ds * cosf(phys_heading * 0.01745329252f);
            phys_y += ds * sinf(phys_heading * 0.01745329252f);
        } else if (d == LEFT) {
            angular_vel_dps += (28.0f - angular_vel_dps) * 0.35f;
            /* Asymmetric front-wheel scrub during in-place LEFT turn: drf=+145 vs dlf=-100! */
            mock_lf_total -= 100;
            mock_rf_total += 145;
            phys_heading += angular_vel_dps * 0.04f;
        } else if (d == RIGHT) {
            if (s.state == HOME_TURN_ORIGIN || s.state == HOME_TURN_HEADING) saw_right_unwind = 1;
            angular_vel_dps += (-28.0f - angular_vel_dps) * 0.35f;
            mock_lf_total += 145;
            mock_rf_total -= 100;
            phys_heading += angular_vel_dps * 0.04f;
        } else {
            /* Rotational braking coast of 2 kg rear counterweight after STOP (~5.5 deg from full 28 dps)! */
            if (fabsf(angular_vel_dps) > 0.3f) {
                phys_heading += angular_vel_dps * 0.09f;
                angular_vel_dps *= 0.55f;
            } else {
                angular_vel_dps = 0.0f;
            }
        }
        raw_imu_yaw = pose2d_wrap180(phys_heading / POSE_YAW_SCALE);
        pose.driving_forward = (d == FORWARD) ? 1u : 0u;
        pose.in_place_turn   = (d == LEFT || d == RIGHT) ? 1u : 0u;
        yaw_at(t, raw_imu_yaw);
        pose2d_update(&pose, t);

        const VisionFrame *vf = ((guard % 3) == 0) ? &empty_f : NULL;
        if (!sent_ball && s.state == LOOK && phys_x < 600.0f) {
            static VisionFrame bf1 = {.seq = 50, .status = 1, .count = 1, .balls = {{160, 185, 1}}};
            static VisionFrame bf2 = {.seq = 51, .status = 1, .count = 1, .balls = {{160, 205, 1}}};
            d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &bf1, &pose, 0, &lift);
            t += 40;
            yaw_at(t, raw_imu_yaw);
            pose2d_update(&pose, t);
            d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &bf2, &pose, 0, &lift);
            sent_ball = 1;
            continue;
        }
        if (vf) ++empty_f.seq;
        d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, vf, &pose, sent_ball ? 1u : 0u, &lift);
    }

    assert(s.state == HOME_PRE_UNLOAD && saw_right_unwind == 1);
    /* Verify net unwrapped rotation unwound right back to ~0 deg (NOT +720 deg!),
       true physical position is within 75 mm of (0,0) (eliminating 400 mm right drift!),
       and true physical heading is within +/-3.5 deg of 0.0 deg (eliminating +15 deg left overshoot!) */
    assert(fabsf(pose.heading_deg) <= 10.0f);
    assert(sqrtf(phys_x * phys_x + phys_y * phys_y) <= 75.0f);
    assert(fabsf(pose2d_wrap180(phys_heading)) <= HOME_COAST_TOL_DEG);
}

static void test_dual_pin_ir_filter_manual_origin_recal_and_btn4_lift(void) {
    /* 1. Dual-channel 1 ms Schmitt IR filter:
          - S4 (PB1) idle HIGH (active-LOW NPN sensor)
          - DJ5 (PB4) idle LOW (active-HIGH PNP/comparator sensor) */
    ir_counter_reset_filter();
    ir_counter_session_clear();
    uint32_t base_tot = ir_counter_total_get();
    uint32_t t = 1000;
    for (int i = 0; i < 310; ++i) {
        ir_counter_poll_1ms(++t, 1u, 0u, 0u); /* 310 ms startup auto-calibrates S4=1, DJ5=0! */
    }
    assert(ir_counter_total_get() == base_tot);

    /* 2 ms EMI noise glitch on S4 MUST be rejected (< 4 ms hold)! */
    ir_counter_poll_1ms(++t, 0u, 0u, 0u);
    ir_counter_poll_1ms(++t, 0u, 0u, 0u);
    for (int i = 0; i < 20; ++i) ir_counter_poll_1ms(++t, 1u, 0u, 0u);
    assert(ir_counter_total_get() == base_tot);

    /* 4 balls pass S4 (PB1 active-LOW), and 5th ball STOPS PERMANENTLY blocking DJ5 (PB4 active-HIGH = 1)! */
    for (int b = 0; b < 4; ++b) {
        for (int k = 0; k < 6; ++k) ir_counter_poll_1ms(++t, 0u, 0u, 0u); /* 6 ms block -> +1 count! */
        for (int k = 0; k < 90; ++k) ir_counter_poll_1ms(++t, 1u, 0u, 0u);
    }
    assert(ir_counter_total_get() == base_tot + 4u);
    /* Ball #5 enters and RESTS inside beam (never returns to idle!) -> MUST STILL COUNT IMMEDIATELY! */
    for (int k = 0; k < 30; ++k) ir_counter_poll_1ms(++t, 1u, 1u, 0u);
    assert(ir_counter_total_get() == base_tot + 5u);

    /* 2. Manual D-pad move shifts pose away from boot Reset, then Button #1 re-calibrates new Home (0,0,0),
          and mid-run 5th IR ball IMMEDIATELY switches to HOME_PRE_TURN with fan=0! */
    Continuous s = {0};
    Pose2D pose;
    LiftCtrl lift;
    BtCmd bt;
    bt_cmd_init(&bt);
    lift_init(&lift);
    mock_lf_total = mock_rf_total = 0;
    yaw_at(t, 15.0f);
    pose2d_init(&pose);
    pose2d_update(&pose, t);

    /* Manually drive car to (x=+950 mm, y=+420 mm, heading=+52 deg) */
    t += 50;
    mock_lf_total += 16000;
    mock_rf_total += 16000;
    yaw_at(t, 67.0f);
    pose2d_update(&pose, t);
    assert(pose.x_mm > 500.0f && fabsf(pose.heading_deg) > 40.0f);

    /* Press Button #1 ($XJBZ!) -> MUST reset current pose to exact (0, 0, 0.0 deg) & start DEPART_FWD! */
    VisionFrame empty_f = {.seq = 1, .status = 1, .count = 0};
    t += 50;
    yaw_at(t, 67.0f);
    uint32_t ir_start = ir_counter_total_get();
    Drive d = continuous_step(&s, t, 0, feed_str(&bt, "$XJBZ!", t), IDLE, &empty_f, &pose, ir_start, &lift);
    assert(s.state == DEPART_FWD && d == FORWARD);
    assert(fabsf(pose.x_mm) < 0.1f && fabsf(pose.y_mm) < 0.1f && fabsf(pose.heading_deg) < 0.1f);

    /* Mid-RUN_BALL when 10th ball hits IR -> MUST immediately enter HOME_PRE_TURN (fan=0, no extra pickup)! */
    VisionFrame bf1 = {.seq = 2, .status = 1, .count = 1, .balls = {{160, 190, 1}}};
    VisionFrame bf2 = {.seq = 3, .status = 1, .count = 1, .balls = {{160, 195, 1}}};
    t += 40; yaw_at(t, 67.0f); continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &bf1, &pose, ir_start + BALLS_PER_TRIP - 1u, &lift);
    t += 40; yaw_at(t, 67.0f); d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &bf2, &pose, ir_start + BALLS_PER_TRIP - 1u, &lift);
    assert(s.state == RUN_BALL && continuous_should_run_fan(&s) == 1);

    t += 40; yaw_at(t, 67.0f);
    d = continuous_step(&s, t, 0, BT_EVENT_NONE, IDLE, &bf2, &pose, ir_start + BALLS_PER_TRIP, &lift);
    assert(s.state == HOME_PRE_TURN && s.home_reason == HOME_REASON_FULL_BIN && d == STOP);
    assert(continuous_should_run_fan(&s) == 0);

    /* Pressing manual D-pad ($QJ!) mid-home MUST immediately terminate auto mode to READY_KEY! */
    t += 40;
    d = continuous_step(&s, t, 0, feed_str(&bt, "$QJ!", t), IDLE, NULL, &pose, ir_start + 5u, &lift);
    assert(s.state == READY_KEY && !continuous_is_active(&s) && continuous_should_run_fan(&s) == 0);

    /* 3. Button #4 auto lift cycle: Rise(22s) -> Hold(10s) -> Auto Fall(27s) -> IDLE */
    assert(lift_start_auto_cycle(&lift, t) == 1);
    lift_step(&lift, t + 60);
    assert(lift.state == LIFT_ST_AUTO_RISE && mock_lift_in1 == 1 && mock_lift_in2 == 0);
    lift_step(&lift, t + 60 + LIFT_RISE_TIME_MS + 10);
    assert(lift.state == LIFT_ST_AUTO_HOLD && mock_lift_in1 == 0 && mock_lift_in2 == 0);
    lift_step(&lift, t + 60 + LIFT_RISE_TIME_MS + 10 + LIFT_HOLD_TIME_MS + 10);
    lift_step(&lift, t + 60 + LIFT_RISE_TIME_MS + 10 + LIFT_HOLD_TIME_MS + 70);
    assert(lift.state == LIFT_ST_AUTO_FALL && mock_lift_in1 == 0 && mock_lift_in2 == 1);
    lift_step(&lift, t + 60 + LIFT_RISE_TIME_MS + 10 + LIFT_HOLD_TIME_MS + 70 + LIFT_FALL_TIME_MS + 10);
    assert(lift.state == LIFT_ST_IDLE && mock_lift_in1 == 0 && mock_lift_in2 == 0);
}

int main(void) {
    test_max_speed_spin_and_trapezoid_centerline();
    test_fomo_row4_and_high_noise_never_block_empty_spin();
    test_empty_court_single_encoder_and_reverse_imu_spin_home();
    test_all_empty_view_spin_culprits_fixed();
    test_return_home_unwind_scrub_rejection_and_coast_trim();
    test_dual_pin_ir_filter_manual_origin_recal_and_btn4_lift();
    test_bluetooth_buttons_and_btn3_fan_and_lift();
    test_multi_round_5ball_full_lift_unload_and_final_stop();
    test_emergency_stop_cuts_lift_during_unload();
    test_btn3_stop_in_place_return_home_and_stop();
    printf("ALL AUTO-LIFT-UNLOAD + BTN3-GO-HOME + MULTI-ROUND 5-BALL UNIT TESTS PASSED!\n");
    return 0;
}
