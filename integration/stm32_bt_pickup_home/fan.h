#pragma once
#include <stdint.h>

#define FAN_PWM_PERIOD_MS     20u
#define FAN_PWM_DUTY_DEFAULT  20u   /* 20% (4 ms ON / 16 ms OFF in 1 ms SysTick ISR) continuous during pickup */
#define FAN_PWM_DUTY_MIN      5u    /* Live-tunable down to 5% via Bluetooth Left ($ZZ!) */
#define FAN_PWM_DUTY_MAX      100u
#define FAN_PWM_DUTY_STEP     5u
#define FAN_KICK_MS           50u   /* Gentle one-time 50 ms @ 40% soft-start at round start */
#define FAN_KICK_DUTY_PCT     40u
#define FAN_TEST_PULSE_MS     1500u

typedef struct {
    uint8_t running;
    uint8_t kick_active;
    uint8_t pulse_active;
    uint8_t pin_high;
    uint8_t duty_pct;
    uint32_t kick_start_ms;
    uint32_t pulse_start_ms;
    uint32_t pulse_dur_ms;
} FanCtrl;

void fan_hw_init(void);
void fan_hw_write(uint8_t high);

void fan_init(FanCtrl *f);
void fan_set_duty(FanCtrl *f, uint8_t duty_pct);
void fan_set(FanCtrl *f, uint8_t on, uint32_t now_ms);
void fan_pulse(FanCtrl *f, uint32_t duration_ms, uint32_t now_ms);
/* Driven from 1 ms SysTick ISR on target for zero UART-blocking PWM jitter! */
uint8_t fan_step(FanCtrl *f, uint32_t now_ms);
