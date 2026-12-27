#include "ir_counter.h"

typedef struct {
    uint8_t  calibrated;
    uint8_t  idle_level;
    uint8_t  armed;
    uint8_t  last_raw;
    uint16_t stable_ms;
    uint16_t idle_acc_ms;
    uint16_t trig_acc_ms;
} IrChanFilter;

static volatile uint32_t ir_session_cnt = 0;
static volatile uint32_t ir_total_cnt = 0;
static volatile uint32_t ir_last_edge_ms = 0;
static volatile uint8_t  ir_has_edge = 0;
static IrChanFilter ch_s4  = {.idle_level = 1u};
static IrChanFilter ch_dj5 = {.idle_level = 1u};

void ir_counter_reset_filter(void) {
    ch_s4  = (IrChanFilter){.idle_level = 1u};
    ch_dj5 = (IrChanFilter){.idle_level = 1u};
    ir_has_edge = 0;
    ir_last_edge_ms = 0;
}

void ir_counter_on_edge(uint32_t now_ms) {
    if (ir_has_edge && (uint32_t)(now_ms - ir_last_edge_ms) < IR_DEBOUNCE_MS) {
        return;
    }
    ir_last_edge_ms = now_ms;
    ir_has_edge = 1;
    ++ir_session_cnt;
    ++ir_total_cnt;
}

static void step_chan(IrChanFilter *c, uint8_t lvl, uint32_t now_ms, uint8_t mask_busy) {
    lvl = lvl ? 1u : 0u;
    if (!c->calibrated) {
        if (lvl == c->last_raw) {
            if (++c->stable_ms >= 300u) {
                c->idle_level = lvl;
                c->calibrated = 1u;
                c->armed = 1u;
            }
        } else {
            c->last_raw = lvl;
            c->stable_ms = 1u;
        }
        return;
    }
    if (mask_busy) {
        c->trig_acc_ms = 0u;
        return;
    }
    if (lvl == c->idle_level) {
        c->trig_acc_ms = 0u;
        if (!c->armed && ++c->idle_acc_ms >= IR_ARM_IDLE_MS) {
            c->armed = 1u;
        }
    } else {
        c->idle_acc_ms = 0u;
        if (c->armed && ++c->trig_acc_ms >= IR_TRIGGER_HOLD_MS) {
            c->armed = 0u;
            c->trig_acc_ms = 0u;
            ir_counter_on_edge(now_ms);
        }
    }
}

void ir_counter_poll_1ms(uint32_t now_ms, uint8_t s4_pb1_level, uint8_t dj5_pb4_level, uint8_t mask_busy) {
    step_chan(&ch_s4,  s4_pb1_level,  now_ms, mask_busy);
    step_chan(&ch_dj5, dj5_pb4_level, now_ms, mask_busy);
}

uint32_t ir_counter_session_get(void) {
    return ir_session_cnt;
}

uint32_t ir_counter_total_get(void) {
    return ir_total_cnt;
}

void ir_counter_session_clear(void) {
    ir_session_cnt = 0;
}
