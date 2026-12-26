#include "status_led.h"

/* Display only: longer than the IMU driver's 1 s polling interval. */
#define RX_WINDOW_MS 1500u

int led_level(unsigned p, uint32_t t) {
    switch (p) {
    case LED_READY: return t%1000u<150u;
    case LED_WAIT:  return t%500u<150u;
    case LED_SCAN:  return t%200u<100u;
    case LED_RUN:   return 1;
    case LED_OFF:   return 0;
    default:
        if (p>OTHER_FAIL) return 0;
        t%=300u*p+1500u;
        return t<300u*p && t%300u<150u;
    }
}

static unsigned choose(StatusLed *l, const Continuous *s, unsigned imu) {
    Phase p=s->ball.phase;
    switch (s->state) {
    case LOOK:
        l->latched=0; /* only a successful new session clears last fault */
        return LED_WAIT;
    case VERIFY_BALL: case SETTLE: return LED_WAIT;
    case SCAN: return LED_SCAN;
    case RUN_BALL: return p==WAIT_FRAME ? LED_WAIT : LED_RUN;
    default: break;
    }
    /* The key handler can reject a new click without changing session state. */
    if (p==VISION_TIMEOUT || p==RX_ERROR || p==INVALID_FRAME)
        return l->latched=VISION_FAIL;
    if (l->latched) return l->latched;
    switch (s->state) {
    case READY_KEY: return imu;
    case IMU_ERROR: return l->latched=imu==LED_READY ? STALE : imu;
    case SEARCH_TIMEOUT: return l->latched=SEARCH_FAIL;
    case ABORTED:
        if (p==KEY_STOP) return LED_OFF;
        return l->latched=(p==STALL || p==ENCODER_ERROR) ? ENCODER_FAIL : OTHER_FAIL;
    default: return LED_OFF;
    }
}

int led_step(StatusLed *l, const Continuous *s, uint32_t now,
             const imu_diagnostics_t *diag, int fresh) {
    if (diag->received_bytes!=l->bytes) {
        l->last_byte=now;
        l->bytes=diag->received_bytes;
        l->seen=1;
    }
    if (now-l->last_byte>=RX_WINDOW_MS) l->seen=0;
    unsigned imu=fresh ? LED_READY : !l->seen ? NO_BYTES :
                 diag->euler_frames ? STALE : NO_EULER;
    unsigned mode=choose(l,s,imu);
    if (l->pattern!=mode) {
        l->pattern=mode;
        l->since=now;
    }
    return led_level(mode,now-l->since);
}
