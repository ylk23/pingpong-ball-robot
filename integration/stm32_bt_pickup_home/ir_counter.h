#pragma once
#include <stdint.h>

#define IR_DEBOUNCE_MS      80u   /* Min interval between 2 consecutive balls */
#define IR_ARM_IDLE_MS      12u   /* Beam must stay clear for >= 12 ms to re-arm */
#define IR_TRIGGER_HOLD_MS   4u   /* Beam break must persist >= 4 ms (rejects motor EMI spikes!) */

void ir_counter_init(void);
void ir_counter_reset_filter(void);
/* Direct edge entry (kept for unit-test compatibility & immediate debounced count) */
void ir_counter_on_edge(uint32_t now_ms);
/* 1 ms SysTick dual-channel digital Schmitt filter supporting BOTH:
   - Channel A: PB1 (Sensor S4 pin 2 SD4, directly adjacent to IMU wire)
   - Channel B: PB4 (PWM Servo port #5 white signal pin, standard 3-pin plug!)
   Auto-calibrates each pin's idle polarity after 100 ms so active-LOW and active-HIGH both work! */
void ir_counter_poll_1ms(uint32_t now_ms, uint8_t s4_pb1_level, uint8_t dj5_pb4_level, uint8_t mask_busy);
uint32_t ir_counter_session_get(void);
uint32_t ir_counter_total_get(void);
void ir_counter_session_clear(void);
