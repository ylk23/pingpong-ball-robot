#ifndef __Z_LIFT_H__
#define __Z_LIFT_H__

#include "stm32f10x_conf.h"
#include "z_gpio.h"

/*
	Lift driver board: dual-relay reversing board (SRD-05VDC-SL-C).

	Right side:
	  12-24V DC input  -> lift motor power supply
	  Motor output     -> lift gear motor

	Left 8-pin terminal, silkscreen "- 5V + SIGNAL LIMIT LIMIT":
	  pin 1  "-"       -> control ground
	  pin 2  "5V"      -> onboard 5V regulator OUTPUT, not an input
	  pin 3  "+"       -> direction level input A
	  pin 4  "SIGNAL"  -> direction level input B
	  pins 5-6         -> limit switch 1, switch wired across these pins
	  pins 7-8         -> limit switch 2, switch wired across these pins

	The two direction inputs must be complementary: one high and one low.
	Both low is treated as stop by this firmware. NEVER drive both high:
	on this relay board that can energize both relays and short the motor
	supply.

	The board has no PWM/ENA input, so the lift runs at fixed speed.

	KPZ32 S5 connector, use a 3P cable on pins 2-4:
	  S5 pin 2 GND       -> board "-"
	  S5 pin 3 SD5 / PA6 -> board "+"
	  S5 pin 4 SA5 / PA4 -> board "SIGNAL"
	  S5 pin 1 5V        -> leave unconnected

	Do not connect the board's 5V output to S5 5V or to the STM32 5V pin.
	The STM32 and the driver board must share GND.

	The board has two limit-switch input pairs. In the vendor example each
	mechanical switch is wired across one pair and the board stops the
	corresponding direction. Verify the actual board behavior before use.
	The STM32 S4 inputs are optional. Set LIFT_USE_LIMIT to 1 only if S4 is
	also wired to the same limit switches.

	If up/down is reversed, swap the two signal wires or swap PA6/PA4 in
	the LIFT_IN1/LIFT_IN2 macros below.
*/

#define LIFT_IN1_PORT			GPIOA
#define LIFT_IN1_PIN			GPIO_Pin_6
#define LIFT_IN2_PORT			GPIOA
#define LIFT_IN2_PIN			GPIO_Pin_4

#define LIFT_UP_LIMIT_PORT		GPIOB
#define LIFT_UP_LIMIT_PIN		GPIO_Pin_1
#define LIFT_DOWN_LIMIT_PORT	GPIOA
#define LIFT_DOWN_LIMIT_PIN		GPIO_Pin_3

#define LIFT_KEY_PORT			GPIOA
#define LIFT_KEY_PIN				GPIO_Pin_11
#define LIFT_KEY_READ()			GPIO_ReadInputDataBit(LIFT_KEY_PORT, LIFT_KEY_PIN)
#define LIFT_KEY_DEBOUNCE_MS	30

#define LIFT_IN1(x)				gpioA_pin_set(6, x)
#define LIFT_IN2(x)				gpioA_pin_set(4, x)
#define LIFT_UP_LIMIT_READ()	(GPIO_ReadInputDataBit(LIFT_UP_LIMIT_PORT, LIFT_UP_LIMIT_PIN) == 0)
#define LIFT_DOWN_LIMIT_READ()	(GPIO_ReadInputDataBit(LIFT_DOWN_LIMIT_PORT, LIFT_DOWN_LIMIT_PIN) == 0)

/* 0: limits handled by the driver board. 1: S4 also wired to the limits. */
#define LIFT_USE_LIMIT			0

#define LIFT_REVERSE_DELAY_MS	50
#define LIFT_HOLD_TIME_MS		10000
#define LIFT_RISE_TIME_MS		22000
#define LIFT_FALL_TIME_MS		27000
#define LIFT_MANUAL_TIMEOUT_MS	30000

enum {
	LIFT_IDLE = 0,
	LIFT_RISING,
	LIFT_HOLDING,
	LIFT_FALLING,
	LIFT_MANUAL_UP,
	LIFT_MANUAL_DOWN,
};

extern u8 lift_state;

void setup_lift(void);
void loop_lift(void);
u8 lift_request(void);
u8 lift_is_busy(void);
u8 lift_done(void);
u8 lift_manual_up(void);
u8 lift_manual_down(void);
void lift_manual_stop(void);

#endif

