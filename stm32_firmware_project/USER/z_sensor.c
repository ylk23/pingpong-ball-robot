#include "z_rcc.h"		//配置时钟文件
#include "z_gpio.h"		//配置IO口文件
#include "z_global.h"	//存放全局变量
#include "z_delay.h"	//存放延时函数
#include "z_type.h"		//存放类型定义
#include "z_usart.h"	//存放串口功能文件
#include "z_timer.h"	//存放定时器功能文件
#include "z_ps2.h"		//存放索尼手柄
#include "z_w25q64.h"	//存储芯片的操作
#include "z_adc.h"		//ADC初始化
#include <stdio.h>		//标准库文件
#include <string.h>		//标准库文件
#include <math.h>		//标准库文件
#include "z_kinematics.h"	//逆运动学算法
#include "stm32f10x_iwdg.h"
#include "z_sensor.h"
#include "z_action.h"
#include "z_main.h"

u16 kms_y = 0;
u8 get_count = 0;
u8 carry_step = 0;
static volatile u32 ir_count = 0;
static volatile u32 ball_total_count = 0;	//总计数：只增不清，仅复位清0
int car_speed_sensor = 1000;        //小车智能功能速度，范围0~1000
/*
	智能功能代码
	
	IO口分布
	双路循迹传感器 S1 
	
	超声波传感器 S3  TRIG - PB0 - 白线  Echo - PA2 - 绿线
		
*/


//初始化传感器IO口
void setup_sensor(void) {
	setup_xunji();
	setup_csb();
	setup_ir_counter();
	setup_key1();
}

/*************************************************************
功能介绍：初始化红外对射计数模块（NPN输出，低电平有效）
接线说明：红外OUT接PB1，模块VCC接5V，GND接GND；PB1使用输入上拉
函数参数：无
返回值：  无
*************************************************************/
/*************************************************************
功能介绍：初始化KEY1按键（PA8，输入上拉，按下接地）
         注意：dj_io_init()里PA8原配置为推挽输出，
         这里会重新配置回输入上拉，不影响其他舵机口
*************************************************************/
void setup_key1(void) {
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

void setup_ir_counter(void) {
	GPIO_InitTypeDef GPIO_InitStructure;
	EXTI_InitTypeDef EXTI_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

	GPIO_InitStructure.GPIO_Pin  = IR_COUNTER_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(IR_COUNTER_PORT, &GPIO_InitStructure);

	GPIO_EXTILineConfig(IR_COUNTER_EXTI_PORT_SRC, IR_COUNTER_EXTI_PIN_SRC);
	EXTI_InitStructure.EXTI_Line    = IR_COUNTER_EXTI_LINE;
	EXTI_InitStructure.EXTI_Mode   = EXTI_Mode_Interrupt;
	EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
	EXTI_InitStructure.EXTI_LineCmd = ENABLE;
	EXTI_Init(&EXTI_InitStructure);

	NVIC_InitStructure.NVIC_IRQChannel = IR_COUNTER_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

u32 ir_counter_get(void) {
	return ir_count;
}

u32 ball_total_get(void) {
	return ball_total_count;
}

void ir_counter_clear(void) {
	ir_count = 0;
}

u8 ir_counter_get_level(void) {
	return GPIO_ReadInputDataBit(IR_COUNTER_PORT, IR_COUNTER_PIN);
}

/*************************************************************
功能介绍：KEY1(PA8) 按键检测，用于叶轮手动开关
         按一下翻转一次叶轮状态；20ms轮询消抖
函数参数：无
返回值：  1=检测到一次有效按下  0=无按键
*************************************************************/
u8 key1_pressed(void) {
    static u8 stable = 1;        /* 稳定电平：1松开 0按下 */
    static u8 last_raw = 1;      /* 上次采样原始电平 */
    static u32 sample_tick = 0;
    u8 raw;
    u8 pressed = 0;

    if((millis() - sample_tick) < 20) return 0;  /* 20ms采样一次 */
    sample_tick = millis();

    raw = GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_8);

    if(raw == last_raw) {                        /* 电平稳定 */
        if(stable == 1 && raw == 0) {            /* 从松开变按下：有效触发 */
            pressed = 1;
        }
        stable = raw;
    } else {
        last_raw = raw;                          /* 电平变化，等待稳定 */
    }

    return pressed;
}

void EXTI1_IRQHandler(void) {
	if(EXTI_GetITStatus(IR_COUNTER_EXTI_LINE) != RESET) {
		EXTI_ClearITPendingBit(IR_COUNTER_EXTI_LINE);
		ir_count++;
		ball_total_count++;

		/* 每球翻转LED，方便肉眼确认计数 */
		if(GPIO_ReadOutputDataBit(GPIOB, GPIO_Pin_13)) {
			nled_on();
		} else {
			nled_off();
		}
	}
}


void setup_csb(void){
	setup_ultrasonic();
}

 // 循迹左 A0  A1  循迹右 B0 A2
void setup_xunji(void) {
	GPIO_InitTypeDef GPIO_InitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);  
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1; 
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;   
	GPIO_Init(GPIOA, &GPIO_InitStructure); 	
}

void csb_Delay_Us(uint16_t time)  //延时函数
{ 
	uint16_t i,j;
	for(i=0;i<time;i++)
  		for(j=0;j<9;j++);
}

/*************************************************************
函数名称：get_csb_value()
功能介绍：采集超声波数据
函数参数：无
返回值：  采集的数据  
*************************************************************/
int get_csb_value(void) {
	return (int)ultrasonic_get_cm(0);
#if 0
	u16 csb_t;
	long timeout= 0;
	Trig(1);
	csb_Delay_Us(30);
	Trig(0);
	timeout= 0;
	while(Echo() == 0&&(timeout++<10000)) //等待接收口高电平输出
	if(timeout>=500000)return 0;
	TIM_SetCounter(TIM3,0);//清除计数
	TIM_Cmd(TIM3, ENABLE);  //使能TIMx外设
	while(Echo() == 1&&(timeout++<10000))
	if(timeout>=500000)return 0;
	TIM_Cmd(TIM3, DISABLE);  //使能TIMx外设      
	csb_t = TIM_GetCounter(TIM3);//获取时间,分辨率为1US
	//340m/s = 0.017cm/us
	if(csb_t < 25000) {
		//sprintf((char *)cmd_return, "csb_time=%d\r\n", (int)(csb_t*0.17));
		//uart1_send_str(cmd_return);
		csb_t = csb_t*0.017;
		return csb_t;
	}
	return 0;
#endif
}

/*************************************************************
功能介绍：处理超声波采集到的数据，取采集到的中间值
函数参数：无
返回值：  处理后的超声波数据  
*************************************************************/
int get_adc_csb_middle() {
	return (int)ultrasonic_get_cm(0);
}

/*************************************************************
功能介绍：判断超声波检测的距离，小于20cm时左转避障，大于20cm时前进
函数参数：无
返回值：  无
*************************************************************/
void ziyou_bizhang(){
	static u32 systick_ms_bak = 0;
	static int bz_mode = 0;
	static u32 bizhang_delay = 100;
	int adc_csb;
	if(millis() - systick_ms_bak > bizhang_delay) {
		systick_ms_bak = millis();
		adc_csb = get_adc_csb_middle();//获取a0的ad值，计算出距离
		bizhang_delay = 100;
		if(adc_csb > 0 && adc_csb < 20) {//有有效回波且距离低于20cm才左转
			if(bz_mode!=1){
				car_run(-car_speed_sensor,car_speed_sensor,-car_speed_sensor,car_speed_sensor);
				bizhang_delay = 1000;
				bz_mode = 1;
			}
		} else {
			if(bz_mode!=2){
				car_run(car_speed_sensor,car_speed_sensor,car_speed_sensor,car_speed_sensor);
				bz_mode = 2;
			}
		}
	}
}

/*************************************************************
功能介绍：循迹传感器探测部位在黑线上时返回0，不在线上返回1
函数参数：无
返回值：  无
*************************************************************/
/*************************************************************
功能介绍：运动捡球避障状态机（与KEY1运动捡球联动）
  仅在 pickup_running=1（运动捡球进行中）时生效。
  三路超声波：0=左前(S3/PA2) 1=右前(S4/PA3) 2=前中(S6/PA5)
  避障策略：
    前方<25cm：左转避让（1秒），期间叶轮不停
    左侧近、右侧远：右转避让
    右侧近、左侧远：左转避让
    避让后回到前进，速度不变
  说明：车实测正值为后退，故前进=负速度（与KEY1启动一致）
*************************************************************/
volatile u8 pickup_running = 0;   /* 运动捡球进行中标志，由主状态机置位/清零 */

#define BIZHANG2_NEAR_CM      25    /* 避障触发距离 cm */
#define BIZHANG2_TURN_MS      1000  /* 避让转向持续时间 ms */
#define BIZHANG2_CHECK_MS     150   /* 超声波决策间隔 ms */

void loop_pickup_bizhang(void) {
    static u32 check_tick = 0;
    static u32 turn_start = 0;
    static u8  turning = 0;        /* 0=正常前进 1=正在避让转向 */
    u16 dl, dr, dm;
    u32 now = millis();

    /* 只在运动捡球运行中避障；停止时不干预 */
    if(!pickup_running) {
        turning = 0;
        return;
    }

    /* 正在避让转向：转满时长后恢复前进 */
    if(turning) {
        if((now - turn_start) >= BIZHANG2_TURN_MS) {
            turning = 0;
            car_run(-MOVE_PICKUP_SPEED, -MOVE_PICKUP_SPEED, -MOVE_PICKUP_SPEED, -MOVE_PICKUP_SPEED);
        }
        return;
    }

    /* 周期性读三路超声波并决策 */
    if((now - check_tick) < BIZHANG2_CHECK_MS) return;
    check_tick = now;

    dl = ultrasonic_get_cm(0);   /* 左前 */
    dr = ultrasonic_get_cm(1);   /* 右前 */
    dm = ultrasonic_get_cm(2);   /* 前中 */

    /* 前中最近或有有效回波<阈值：统一左转避让 */
    if((dm > 0 && dm < BIZHANG2_NEAR_CM) ||
       (dl > 0 && dl < BIZHANG2_NEAR_CM && dr == 0) ||
       (dr > 0 && dr < BIZHANG2_NEAR_CM && dl == 0)) {
        car_run(MOVE_PICKUP_SPEED, -MOVE_PICKUP_SPEED, MOVE_PICKUP_SPEED, -MOVE_PICKUP_SPEED);  /* 原地左转（正值已含右轮反向） */
        turning = 1;
        turn_start = now;
        return;
    }

    /* 左右都有回波且都近：选较远的一侧转 */
    if(dl > 0 && dl < BIZHANG2_NEAR_CM && dr > 0 && dr < BIZHANG2_NEAR_CM) {
        if(dl > dr) {
            car_run(MOVE_PICKUP_SPEED, -MOVE_PICKUP_SPEED, MOVE_PICKUP_SPEED, -MOVE_PICKUP_SPEED);  /* 左转 */
        } else {
            car_run(-MOVE_PICKUP_SPEED, MOVE_PICKUP_SPEED, -MOVE_PICKUP_SPEED, MOVE_PICKUP_SPEED);  /* 右转 */
        }
        turning = 1;
        turn_start = now;
        return;
    }

    /* 前方安全：保持前进（KEY1启动时已设，这里兜底） */
}

void zhineng_xunji(){
	static u32 systick_ms_bak = 0;	
	static int xj_mode = 0;
	if(millis() - systick_ms_bak > 100){
		systick_ms_bak = millis();
		if(xj_l() == 0 && xj_r() == 0){
			if(xj_mode!=1){
				car_run(car_speed_sensor,car_speed_sensor,car_speed_sensor,car_speed_sensor);		
				xj_mode = 1;
			}
		}else if (xj_l() == 1 && xj_r() == 0){
			if(xj_mode!=2){
				car_run(0,car_speed_sensor,0,car_speed_sensor);	
				xj_mode = 2;
			}	
		}else if (xj_l() == 0 && xj_r() == 1){
			if(xj_mode!=3){
				car_run(car_speed_sensor,0,car_speed_sensor,0);		
				xj_mode = 3;
			}
		}
	}
}


