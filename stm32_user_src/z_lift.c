#include "z_lift.h"
#include "z_global.h"
#include "z_timer.h"
#include "z_delay.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
u8 lift_state = LIFT_IDLE;
static u32 lift_tick = 0;
static u8 lift_done_flag = 0;
static u8 lift_key_stable = 1;
static u8 lift_key_last_raw = 1;
static u32 lift_key_change_tick = 0;

static void lift_motor_stop(void) {
	LIFT_IN1(0);
	LIFT_IN2(0);
}

static void lift_motor_drive(u8 up) {
	lift_motor_stop();
	tb_delay_ms(LIFT_REVERSE_DELAY_MS);
	if(up) {
		LIFT_IN1(1);
		LIFT_IN2(0);
	} else {
		LIFT_IN1(0);
		LIFT_IN2(1);
	}
}

static void lift_motor_up(void) {
	lift_motor_drive(1);
}

static void lift_motor_down(void) {
	lift_motor_drive(0);
}

static u8 lift_start(u8 state) {
	if(lift_state != LIFT_IDLE) {
		return 0;
	}
	if((state == LIFT_RISING || state == LIFT_MANUAL_UP) &&
	   LIFT_USE_LIMIT && LIFT_UP_LIMIT_READ()) {
		return 0;
	}
	if((state == LIFT_FALLING || state == LIFT_MANUAL_DOWN) &&
	   LIFT_USE_LIMIT && LIFT_DOWN_LIMIT_READ()) {
		return 0;
	}

	lift_state = state;
	lift_tick = millis();
	if(state == LIFT_RISING || state == LIFT_MANUAL_UP) {
		lift_motor_up();
	} else {
		lift_motor_down();
	}
	return 1;
}

void setup_lift(void) {
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

	GPIO_InitStructure.GPIO_Pin = LIFT_IN1_PIN | LIFT_IN2_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	lift_motor_stop();

#if LIFT_USE_LIMIT
	GPIO_InitStructure.GPIO_Pin = LIFT_UP_LIMIT_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = LIFT_DOWN_LIMIT_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
#endif

	GPIO_InitStructure.GPIO_Pin = LIFT_KEY_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(LIFT_KEY_PORT, &GPIO_InitStructure);

	lift_state = LIFT_IDLE;
	lift_key_stable = 1;
	lift_key_last_raw = 1;
	lift_key_change_tick = 0;
}

u8 lift_request(void) {
	lift_done_flag = 0;
	return lift_start(LIFT_RISING);
}

u8 lift_is_busy(void) {
	return (lift_state != LIFT_IDLE);
}

u8 lift_done(void) {
	if(lift_done_flag) {
		lift_done_flag = 0;
		return 1;
	}
	return 0;
}

u8 lift_manual_up(void) {
	return lift_start(LIFT_MANUAL_UP);
}

u8 lift_manual_down(void) {
	return lift_start(LIFT_MANUAL_DOWN);
}

void lift_manual_stop(void) {
	lift_motor_stop();
	lift_state = LIFT_IDLE;
}

void loop_lift(void) {
	u32 elapsed;
	u8 key_raw;

	key_raw = LIFT_KEY_READ();
	if(key_raw != lift_key_last_raw) {
		lift_key_last_raw = key_raw;
		lift_key_change_tick = millis();
	}
	if(key_raw == lift_key_stable) {
		lift_key_change_tick = millis();
	} else if((millis() - lift_key_change_tick) >= LIFT_KEY_DEBOUNCE_MS) {
		if(lift_key_stable == 1 && key_raw == 0 && lift_state == LIFT_IDLE) {
			lift_request();
		}
		lift_key_stable = key_raw;
	}

	if(lift_state == LIFT_IDLE) {
		return;
	}

	elapsed = millis() - lift_tick;

	switch(lift_state) {
		case LIFT_RISING:
			if((LIFT_USE_LIMIT && LIFT_UP_LIMIT_READ()) ||
			   elapsed >= LIFT_RISE_TIME_MS) {
				lift_motor_stop();
				lift_state = LIFT_HOLDING;
				lift_tick = millis();
			}
			break;

		case LIFT_HOLDING:
			if(elapsed >= LIFT_HOLD_TIME_MS) {
				lift_state = LIFT_FALLING;
				lift_tick = millis();
				lift_motor_down();
			}
			break;

		case LIFT_FALLING:
			if((LIFT_USE_LIMIT && LIFT_DOWN_LIMIT_READ()) ||
			   elapsed >= LIFT_FALL_TIME_MS) {
				lift_motor_stop();
				lift_state = LIFT_IDLE;
			}
			break;

		case LIFT_MANUAL_UP:
			if((LIFT_USE_LIMIT && LIFT_UP_LIMIT_READ()) ||
			   elapsed >= LIFT_MANUAL_TIMEOUT_MS) {
				lift_motor_stop();
				lift_state = LIFT_IDLE;
			}
			break;

		case LIFT_MANUAL_DOWN:
			if((LIFT_USE_LIMIT && LIFT_DOWN_LIMIT_READ()) ||
			   elapsed >= LIFT_MANUAL_TIMEOUT_MS) {
				lift_motor_stop();
				lift_state = LIFT_IDLE;
			}
			break;

		default:
			lift_motor_stop();
			lift_state = LIFT_IDLE;
			break;
	}
}
