#include "bt_cmd.h"
#include <string.h>

void bt_cmd_init(BtCmd *bt) {
    memset(bt, 0, sizeof(*bt));
}

static int streq_ci(const char *a, const char *b) {
    while (*a && *b) {
        char ca = (*a >= 'a' && *a <= 'z') ? (char)(*a - 32) : *a;
        char cb = (*b >= 'a' && *b <= 'z') ? (char)(*b - 32) : *b;
        if (ca != cb) return 0;
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

static BtEvent latch_debounced_btn(BtCmd *bt, uint32_t now_ms, BtEvent ev) {
    bt->suppress_tz = 1;
    bt->press_ms = now_ms;
    if (bt->has_btn_once && bt->last_btn_ev == ev &&
        (uint32_t)(now_ms - bt->last_btn_ms) < BT_REPEAT_DEBOUNCE_MS) {
        return BT_EVENT_NONE;
    }
    bt->has_btn_once = 1;
    bt->last_btn_ev = ev;
    bt->last_btn_ms = now_ms;
    return ev;
}

static BtEvent eval_frame(BtCmd *bt, const char *f, uint32_t now_ms) {
    /* Button #1 ($XJBZ!): Calibrate current pose as Home (0,0,0) & start autonomous pickup */
    if (streq_ci(f, "$XJBZ!")) {
        bt->suppress_tz = 1;
        bt->press_ms = now_ms;
        if (bt->has_started_once && (uint32_t)(now_ms - bt->last_start_ms) < BT_REPEAT_DEBOUNCE_MS) {
            return BT_EVENT_NONE;
        }
        bt->has_started_once = 1;
        bt->last_start_ms = now_ms;
        return BT_EVENT_START;
    }

    /* Button #2 ($ZYBZ!): Immediate Emergency Stop (suppresses follow-up release $TZ!) */
    if (streq_ci(f, "$ZYBZ!")) {
        bt->suppress_tz = 1;
        bt->press_ms = now_ms;
        return BT_EVENT_STOP;
    }

    /* Button #3: Stop in place -> Return to Home (0,0,0 deg) -> Complete STOP */
    if (streq_ci(f, "$HOME!") || streq_ci(f, "$GO_HOME!") || streq_ci(f, "HOME") ||
        streq_ci(f, "$BTN3!") || streq_ci(f, "BTN3") || streq_ci(f, "$3!") ||
        streq_ci(f, "$LIFT_BTN!") || streq_ci(f, "LIFT_BTN") ||
        streq_ci(f, "$FAN_BTN!") || streq_ci(f, "FAN_BTN")) {
        return latch_debounced_btn(bt, now_ms, BT_EVENT_GO_HOME);
    }

    /* Button #4 ($LIFT! / $BTN4! / BTN4 / $4!): Automatic Lift Cycle (Rise 22s -> Hold 10s -> Fall 27s) */
    if (streq_ci(f, "$LIFT!") || streq_ci(f, "LIFT") ||
        streq_ci(f, "$BTN4!") || streq_ci(f, "BTN4") || streq_ci(f, "$4!") ||
        streq_ci(f, "$LIFT_AUTO!") || streq_ci(f, "LIFT_AUTO")) {
        return latch_debounced_btn(bt, now_ms, BT_EVENT_LIFT_AUTO);
    }

    /* Original Car Bluetooth D-Pad Manual Movement Controls:
       IMPORTANT: Clear suppress_tz = 0 so releasing finger ($TZ!) stops wheels immediately! */
    if (streq_ci(f, "$QJ!")) {
        bt->suppress_tz = 0;
        return BT_EVENT_MANUAL_FWD;
    }
    if (streq_ci(f, "$HT!")) {
        bt->suppress_tz = 0;
        return BT_EVENT_MANUAL_BACK;
    }
    if (streq_ci(f, "$ZZ!")) {
        bt->suppress_tz = 0;
        return BT_EVENT_MANUAL_LEFT;
    }
    if (streq_ci(f, "$YZ!")) {
        bt->suppress_tz = 0;
        return BT_EVENT_MANUAL_RIGHT;
    }
    if (streq_ci(f, "$ZPY!")) {
        bt->suppress_tz = 0;
        return BT_EVENT_MANUAL_STRAFE_L;
    }
    if (streq_ci(f, "$YPY!")) {
        bt->suppress_tz = 0;
        return BT_EVENT_MANUAL_STRAFE_R;
    }

    if (streq_ci(f, "$STOP!") || streq_ci(f, "$WAKE!") || streq_ci(f, "$DJR!")) {
        bt->suppress_tz = 0;
        return BT_EVENT_STOP;
    }

    /* Optional explicit commands */
    if (streq_ci(f, "$LIFT_TOGGLE!") || streq_ci(f, "LIFT_TOGGLE")) {
        return latch_debounced_btn(bt, now_ms, BT_EVENT_LIFT_TOGGLE);
    }
    if (streq_ci(f, "$FAN-!"))      return latch_debounced_btn(bt, now_ms, BT_EVENT_FAN_DUTY_DOWN);
    if (streq_ci(f, "$FAN+!"))      return latch_debounced_btn(bt, now_ms, BT_EVENT_FAN_DUTY_UP);
    if (streq_ci(f, "$FAN_ON!"))    return BT_EVENT_FAN_ON;
    if (streq_ci(f, "$FAN_OFF!"))   return BT_EVENT_FAN_OFF;
    if (streq_ci(f, "$FAN_TEST!"))  return BT_EVENT_FAN_TEST;
    if (streq_ci(f, "$LIFT_UP!"))   return BT_EVENT_LIFT_UP;
    if (streq_ci(f, "$LIFT_DOWN!")) return BT_EVENT_LIFT_DOWN;
    if (streq_ci(f, "$LIFT_STOP!")) return BT_EVENT_LIFT_STOP;
    if (streq_ci(f, "$LOG!") || streq_ci(f, "LOG")) return BT_EVENT_DUMP_LOG;

    /* $TZ! / $DST!: ignore ONLY if automatic finger-release right after latched Button #1/#2/#3/#4;
       for D-pad release ($QJ!/$HT!/$ZZ!/$YZ!/$ZPY!/$YPY!) or standalone Stop tap, stops immediately! */
    if (streq_ci(f, "$TZ!") || streq_ci(f, "$DST!")) {
        if (bt->suppress_tz && (uint32_t)(now_ms - bt->press_ms) <= BT_RELEASE_SUPPRESS_MS) {
            bt->suppress_tz = 0;
            return BT_EVENT_RELEASE_IGNORED;
        }
        bt->suppress_tz = 0;
        return BT_EVENT_STOP;
    }

    return BT_EVENT_NONE;
}

BtEvent bt_cmd_feed(BtCmd *bt, uint8_t byte, uint32_t now_ms) {
    if (bt->in_frame && (uint32_t)(now_ms - bt->frame_start_ms) > 200u) {
        if (bt->buf[0] != '$') {
            bt->buf[bt->len] = '\0';
            bt->in_frame = 0;
            bt->len = 0;
            BtEvent ev = eval_frame(bt, bt->buf, now_ms);
            if (ev != BT_EVENT_NONE) return ev;
        } else {
            bt->in_frame = 0;
            bt->len = 0;
        }
    }

    if (byte == '$') {
        bt->in_frame = 1;
        bt->len = 0;
        bt->buf[bt->len++] = '$';
        bt->frame_start_ms = now_ms;
        return BT_EVENT_NONE;
    }

    if (byte == '\r' || byte == '\n') {
        if (bt->in_frame && bt->len > 0) {
            bt->buf[bt->len] = '\0';
            bt->in_frame = 0;
            bt->len = 0;
            return eval_frame(bt, bt->buf, now_ms);
        }
        bt->in_frame = 0;
        bt->len = 0;
        return BT_EVENT_NONE;
    }

    if (!bt->in_frame) {
        if (byte == ' ' || byte == '\0') return BT_EVENT_NONE;
        bt->in_frame = 1;
        bt->len = 0;
        bt->frame_start_ms = now_ms;
    }

    if (bt->len < sizeof(bt->buf) - 1u) {
        bt->buf[bt->len++] = (char)byte;
    } else {
        bt->in_frame = 0;
        bt->len = 0;
        return BT_EVENT_NONE;
    }

    if (byte == '!' || bt->buf[0] != '$') {
        bt->buf[bt->len] = '\0';
        if (byte == '!') {
            bt->in_frame = 0;
            bt->len = 0;
            return eval_frame(bt, bt->buf, now_ms);
        }
        BtEvent ev = eval_frame(bt, bt->buf, now_ms);
        if (ev != BT_EVENT_NONE) {
            bt->in_frame = 0;
            bt->len = 0;
            return ev;
        }
    }
    return BT_EVENT_NONE;
}
