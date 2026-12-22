#include <z_ultrasonic.h>
#include <z_timer.h>

#include <stm32f10x_gpio.h>
#include <stm32f10x_rcc.h>
#include <stm32f10x_tim.h>

enum {
	ULTRA_IDLE = 0,
	ULTRA_WAIT_RISE,
	ULTRA_ECHO_HIGH,
	ULTRA_DONE
};

typedef struct {
	u8 state;
	u8 sample_count;
	u8 sample_index;
	u16 rise_us;
	u16 pulse_us;
	u16 raw_cm;
	u16 filtered_cm;
	u16 samples[ULTRASONIC_FILTER_SIZE];
} ultrasonic_channel_t;

static ultrasonic_channel_t ultra_channel[ULTRASONIC_NUM];
static u8 ultra_measure_active = 0;
static u32 ultra_measure_start_ms = 0;
static u32 ultra_last_trigger_ms = 0;

static GPIO_TypeDef *const ultra_echo_port[ULTRASONIC_NUM] = {
	ULTRASONIC_ECHO1_PORT,
	ULTRASONIC_ECHO2_PORT,
	ULTRASONIC_ECHO3_PORT
};

static const u16 ultra_echo_pin[ULTRASONIC_NUM] = {
	ULTRASONIC_ECHO1_PIN,
	ULTRASONIC_ECHO2_PIN,
	ULTRASONIC_ECHO3_PIN
};

static void ultra_timer_init(void) {
	TIM_TimeBaseInitTypeDef timer;

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
	TIM_DeInit(TIM3);

	timer.TIM_Period = 0xFFFF;
	timer.TIM_Prescaler = 71;
	timer.TIM_ClockDivision = TIM_CKD_DIV1;
	timer.TIM_CounterMode = TIM_CounterMode_Up;
	timer.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM3, &timer);
	TIM_ARRPreloadConfig(TIM3, DISABLE);
	TIM_SetCounter(TIM3, 0);
	TIM_Cmd(TIM3, ENABLE);
}

static void ultra_delay_us(u16 delay_us) {
	u16 start = (u16)TIM_GetCounter(TIM3);

	while((u16)(TIM_GetCounter(TIM3) - start) < delay_us) {
	}
}

static u16 ultra_distance_from_pulse(u16 pulse_us) {
	u32 distance_cm;

	distance_cm = ((u32)pulse_us * 17UL + 500UL) / 1000UL;
	if(distance_cm < ULTRASONIC_MIN_CM || distance_cm > ULTRASONIC_MAX_CM) {
		return 0;
	}
	return (u16)distance_cm;
}

static void ultra_sample_add(ultrasonic_channel_t *channel, u16 distance_cm) {
	u8 i;
	u8 j;
	u16 sorted[ULTRASONIC_FILTER_SIZE];

	channel->raw_cm = distance_cm;
	if(distance_cm == 0) {
		return;
	}

	channel->samples[channel->sample_index] = distance_cm;
	channel->sample_index = (channel->sample_index + 1) % ULTRASONIC_FILTER_SIZE;
	if(channel->sample_count < ULTRASONIC_FILTER_SIZE) {
		channel->sample_count++;
	}

	for(i = 0; i < channel->sample_count; i++) {
		sorted[i] = channel->samples[i];
	}
	for(i = 0; i < channel->sample_count; i++) {
		for(j = i + 1; j < channel->sample_count; j++) {
			if(sorted[j] < sorted[i]) {
				u16 temp = sorted[i];
				sorted[i] = sorted[j];
				sorted[j] = temp;
			}
		}
	}
	channel->filtered_cm = sorted[channel->sample_count / 2];
}

void setup_ultrasonic(void) {
	GPIO_InitTypeDef gpio;
	u8 i;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

	gpio.GPIO_Pin = ULTRASONIC_TRIG_PIN;
	gpio.GPIO_Mode = GPIO_Mode_Out_PP;
	gpio.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(ULTRASONIC_TRIG_PORT, &gpio);
	GPIO_ResetBits(ULTRASONIC_TRIG_PORT, ULTRASONIC_TRIG_PIN);

	gpio.GPIO_Pin = ULTRASONIC_ECHO1_PIN | ULTRASONIC_ECHO2_PIN | ULTRASONIC_ECHO3_PIN;
	gpio.GPIO_Mode = GPIO_Mode_IPD;
	GPIO_Init(GPIOA, &gpio);

	for(i = 0; i < ULTRASONIC_NUM; i++) {
		ultra_channel[i].state = ULTRA_IDLE;
		ultra_channel[i].sample_count = 0;
		ultra_channel[i].sample_index = 0;
		ultra_channel[i].pulse_us = 0;
		ultra_channel[i].raw_cm = 0;
		ultra_channel[i].filtered_cm = 0;
	}

	ultra_measure_active = 0;
	ultra_measure_start_ms = 0;
	ultra_last_trigger_ms = millis();
	ultra_timer_init();
}

static void ultrasonic_start_measurement(void) {
	u8 i;

	for(i = 0; i < ULTRASONIC_NUM; i++) {
		ultra_channel[i].state = ULTRA_WAIT_RISE;
		ultra_channel[i].rise_us = 0;
		ultra_channel[i].pulse_us = 0;
	}
	ultra_measure_start_ms = millis();
	ultra_measure_active = 1;

	GPIO_SetBits(ULTRASONIC_TRIG_PORT, ULTRASONIC_TRIG_PIN);
	ultra_delay_us(ULTRASONIC_TRIGGER_PULSE_US);
	GPIO_ResetBits(ULTRASONIC_TRIG_PORT, ULTRASONIC_TRIG_PIN);
}

void loop_ultrasonic(void) {
	u32 now = millis();
	u8 i;
	u8 all_done = 1;

	if(!ultra_measure_active) {
		if((now - ultra_last_trigger_ms) >= ULTRASONIC_TRIGGER_PERIOD_MS) {
			ultra_last_trigger_ms = now;
			ultrasonic_start_measurement();
		}
		return;
	}

	for(i = 0; i < ULTRASONIC_NUM; i++) {
		ultrasonic_channel_t *channel = &ultra_channel[i];

		if(channel->state == ULTRA_WAIT_RISE) {
			if(GPIO_ReadInputDataBit(ultra_echo_port[i], ultra_echo_pin[i])) {
				channel->rise_us = (u16)TIM_GetCounter(TIM3);
				channel->state = ULTRA_ECHO_HIGH;
			}
			all_done = 0;
		} else if(channel->state == ULTRA_ECHO_HIGH) {
			if(!GPIO_ReadInputDataBit(ultra_echo_port[i], ultra_echo_pin[i])) {
				channel->pulse_us = (u16)((u16)TIM_GetCounter(TIM3) - channel->rise_us);
				ultra_sample_add(channel, ultra_distance_from_pulse(channel->pulse_us));
				channel->state = ULTRA_DONE;
			} else {
				all_done = 0;
			}
		} else if(channel->state != ULTRA_DONE) {
			all_done = 0;
		}
	}

	if(all_done || (now - ultra_measure_start_ms) >= ULTRASONIC_MEASURE_WINDOW_MS) {
		for(i = 0; i < ULTRASONIC_NUM; i++) {
			if(ultra_channel[i].state != ULTRA_DONE) {
				ultra_channel[i].raw_cm = 0;
			}
			ultra_channel[i].state = ULTRA_IDLE;
		}
		ultra_measure_active = 0;
	}
}

u16 ultrasonic_get_cm(u8 index) {
	if(index >= ULTRASONIC_NUM) {
		return 0;
	}
	return ultra_channel[index].filtered_cm;
}

u16 ultrasonic_get_raw_cm(u8 index) {
	if(index >= ULTRASONIC_NUM) {
		return 0;
	}
	return ultra_channel[index].raw_cm;
}

u8 ultrasonic_is_ready(u8 index) {
	if(index >= ULTRASONIC_NUM) {
		return 0;
	}
	return (ultra_channel[index].sample_count > 0);
}
