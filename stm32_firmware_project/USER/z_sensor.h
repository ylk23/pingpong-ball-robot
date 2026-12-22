#ifndef __SENSOR_H__
#define __SENSOR_H__

#include <z_ultrasonic.h>

#include "stm32f10x_conf.h"

#define Trig(x) gpioB_pin_set(0, x);
#define Echo() GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_2)

#define xj_l() GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0)
#define xj_r() GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_1)

#define IR_COUNTER_PORT            GPIOB
#define IR_COUNTER_PIN             GPIO_Pin_1
#define IR_COUNTER_EXTI_PORT_SRC   GPIO_PortSourceGPIOB
#define IR_COUNTER_EXTI_PIN_SRC    GPIO_PinSource1
#define IR_COUNTER_EXTI_LINE       EXTI_Line1
#define IR_COUNTER_IRQn            EXTI1_IRQn

//处理智能传感器功能
void setup_sensor(void);

void setup_xunji(void);
void setup_csb(void);
void setup_ir_counter(void);
void setup_key1(void);
u32 ir_counter_get(void);
u32 ball_total_get(void);	//累计总球数（不因流程清0，仅复位清0）
void ir_counter_clear(void);
u8 ir_counter_get_level(void);
u8 key1_pressed(void);	//KEY1(PA8)按下返回1，用于叶轮手动开关

void loop_pickup_bizhang(void);	//运动捡球避障状态机（pickup_running=1时生效）
extern volatile u8 pickup_running;	//运动捡球运行标志
void ziyou_bizhang(void);
void zhineng_xunji(void);
int get_csb_value(void);
int get_adc_csb_middle(void);   

#endif

