#ifndef __Z_ULTRASONIC_H__
#define __Z_ULTRASONIC_H__

#include <stm32f10x_conf.h>

/*
	Three ultrasonic modules on KPZ32.

	All three modules share one trigger line because the board does not
	provide three independent sensor headers after the existing features
	are allocated:

	  module 1: S3  TRIG=PB0 (shared)  ECHO=PA2
	  module 2: S4  TRIG=PB0 (shared)  ECHO=PA3
	  module 3: S6  TRIG=PB0 (shared)  ECHO=PA5

	The S4 SD4/PB1 and S6 SD6/PA7 pins are not used as triggers. PA7 is
	kept for the impeller. Connect PB0 from S3 to the TRIG input of all
	three modules with a splitter.

	Sensor power must be 5 V for the usual HC-SR04-type modules. Set the
	sensor power selector on the board to 5 V.
*/

#define ULTRASONIC_NUM					3

#define ULTRASONIC_TRIG_PORT			GPIOB
#define ULTRASONIC_TRIG_PIN				GPIO_Pin_0

#define ULTRASONIC_ECHO1_PORT			GPIOA
#define ULTRASONIC_ECHO1_PIN			GPIO_Pin_2
#define ULTRASONIC_ECHO2_PORT			GPIOA
#define ULTRASONIC_ECHO2_PIN			GPIO_Pin_3
#define ULTRASONIC_ECHO3_PORT			GPIOA
#define ULTRASONIC_ECHO3_PIN			GPIO_Pin_5

#define ULTRASONIC_TRIGGER_PERIOD_MS	100
#define ULTRASONIC_TRIGGER_PULSE_US		15
#define ULTRASONIC_MEASURE_WINDOW_MS	40
#define ULTRASONIC_FILTER_SIZE			5
#define ULTRASONIC_MIN_CM				2
#define ULTRASONIC_MAX_CM				400

void setup_ultrasonic(void);
void loop_ultrasonic(void);
u16 ultrasonic_get_cm(u8 index);
u16 ultrasonic_get_raw_cm(u8 index);
u8 ultrasonic_is_ready(u8 index);

#endif
