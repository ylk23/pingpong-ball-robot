#pragma once
#include <stdint.h>

/* Ignore automatic App button-release "$TZ!" within 400 ms after latched buttons (BTN1/2/3/4).
   Manual D-pad keys ($QJ!/$HT!/$ZZ!/$YZ!/$ZPY!/$YPY!) do NOT suppress $TZ! so release stops immediately! */
#define BT_RELEASE_SUPPRESS_MS 400u
#define BT_REPEAT_DEBOUNCE_MS  300u

typedef enum {
    BT_EVENT_NONE = 0,
    BT_EVENT_START,             /* Button #1 ($XJBZ!) -> latch new origin (0,0,0) & start mission */
    BT_EVENT_STOP,              /* Button #2 ($ZYBZ!) or D-pad release ($TZ!) or standalone Stop */
    BT_EVENT_GO_HOME,           /* Button #3 ($HOME! / $BTN3! / $LIFT_BTN!) -> stop, return home & stop */
    BT_EVENT_LIFT_AUTO,         /* Button #4 ($LIFT! / $BTN4!) -> Rise(22s) -> Hold(10s) -> Auto Fall(27s) */
    BT_EVENT_MANUAL_FWD,        /* Original App Forward ($QJ!) */
    BT_EVENT_MANUAL_BACK,       /* Original App Backward ($HT!) */
    BT_EVENT_MANUAL_LEFT,       /* Original App Turn Left ($ZZ!) */
    BT_EVENT_MANUAL_RIGHT,      /* Original App Turn Right ($YZ!) */
    BT_EVENT_MANUAL_STRAFE_L,   /* Original App Left Strafe/Pivot ($ZPY!) */
    BT_EVENT_MANUAL_STRAFE_R,   /* Original App Right Strafe/Pivot ($YPY!) */
    BT_EVENT_RELEASE_IGNORED,   /* Automatic release "$TZ!" after latched BTN1..4 safely swallowed */
    BT_EVENT_FAN_DUTY_DOWN,     /* Explicit $FAN-! (-5% impeller PWM duty) */
    BT_EVENT_FAN_DUTY_UP,       /* Explicit $FAN+! (+5% impeller PWM duty) */
    BT_EVENT_FAN_ON,            /* Manual fan continuous ON when idle: $FAN_ON! */
    BT_EVENT_FAN_OFF,           /* Manual fan OFF: $FAN_OFF! */
    BT_EVENT_FAN_TEST,          /* Safe 1.5 s fan pulse when idle: $FAN_TEST! */
    BT_EVENT_LIFT_TOGGLE,       /* Explicit 4-step manual lift toggle: $LIFT_TOGGLE! */
    BT_EVENT_LIFT_UP,           /* Manual lift jog UP: $LIFT_UP! */
    BT_EVENT_LIFT_DOWN,         /* Manual lift jog DOWN: $LIFT_DOWN! */
    BT_EVENT_LIFT_STOP,         /* Manual lift immediate stop: $LIFT_STOP! */
    BT_EVENT_DUMP_LOG           /* Dump Flash black-box flight log: $LOG! */
} BtEvent;

typedef struct {
    char buf[24];
    uint8_t len;
    uint8_t in_frame;
    uint8_t suppress_tz;
    uint8_t has_started_once;
    uint8_t has_btn_once;
    BtEvent last_btn_ev;
    uint32_t press_ms;
    uint32_t last_start_ms;
    uint32_t last_btn_ms;
    uint32_t frame_start_ms;
} BtCmd;

void bt_cmd_init(BtCmd *bt);
BtEvent bt_cmd_feed(BtCmd *bt, uint8_t byte, uint32_t now_ms);
