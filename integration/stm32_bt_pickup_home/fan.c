#include "fan.h"
#include <string.h>

void fan_init(FanCtrl *f) {
    memset(f, 0, sizeof(*f));
    f->duty_pct = FAN_PWM_DUTY_DEFAULT;
    fan_hw_write(0);
}

void fan_set_duty(FanCtrl *f, uint8_t duty_pct) {
    if (duty_pct < FAN_PWM_DUTY_MIN) duty_pct = FAN_PWM_DUTY_MIN;
    if (duty_pct > FAN_PWM_DUTY_MAX) duty_pct = FAN_PWM_DUTY_MAX;
    f->duty_pct = duty_pct;
}

void fan_set(FanCtrl *f, uint8_t on, uint32_t now_ms) {
    if (!f->duty_pct) f->duty_pct = FAN_PWM_DUTY_DEFAULT;
    if (on) {
        if (!f->running) {
            f->running = 1;
            f->kick_active = (f->duty_pct < FAN_KICK_DUTY_PCT) ? 1u : 0u;
            f->kick_start_ms = now_ms;
            f->pin_high = 1;
            fan_hw_write(1);
        }
        f->pulse_active = 0;
    } else {
        f->running = 0;
        f->kick_active = 0;
        f->pulse_active = 0;
        f->pin_high = 0;
        fan_hw_write(0);
    }
}

void fan_pulse(FanCtrl *f, uint32_t duration_ms, uint32_t now_ms) {
    fan_set(f, 1, now_ms);
    f->pulse_active = 1;
    f->pulse_start_ms = now_ms;
    f->pulse_dur_ms = duration_ms;
}

uint8_t fan_step(FanCtrl *f, uint32_t now_ms) {
    if (f->pulse_active && (uint32_t)(now_ms - f->pulse_start_ms) >= f->pulse_dur_ms) {
        fan_set(f, 0, now_ms);
        return 0;
    }
    if (!f->running) {
        if (f->pin_high) {
            f->pin_high = 0;
            fan_hw_write(0);
        }
        return 0;
    }

    uint8_t active_duty = f->duty_pct;
    if (f->kick_active) {
        if ((uint32_t)(now_ms - f->kick_start_ms) >= FAN_KICK_MS) {
            f->kick_active = 0;
        } else if (active_duty < FAN_KICK_DUTY_PCT) {
            active_duty = FAN_KICK_DUTY_PCT;
        }
    }

    uint32_t phase = (uint32_t)(now_ms - f->kick_start_ms) % FAN_PWM_PERIOD_MS;
    uint32_t on_ms = ((uint32_t)active_duty * FAN_PWM_PERIOD_MS) / 100u;
    uint8_t high = (phase < on_ms) ? 1u : 0u;
    if (high != f->pin_high) {
        f->pin_high = high;
        fan_hw_write(high);
    }
    return high;
}
