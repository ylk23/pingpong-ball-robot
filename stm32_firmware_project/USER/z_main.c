/***************************************************************
	*	@笔者	：	tacbo
	*	@日期	：	2020年08月23日
	*	@所属	：	杭州众灵科技
	*	@论坛	：	www.ZL-robot.com
	*	@功能	：	ZL-KPZ51控制板
	
	实现的功能：
	1、手柄按钮控制0-5号舵机，左摇杆控制6-8号电机，右摇杆控制7-9号电机；
	2、zide图形化控制舵机
	3、可脱机存储控制
	
	传感器引脚:
		循迹（S1-PA0 PA1） 
		超声波(S3-PB0 PA2) 
	舵机引脚：
		DJ0-PB3
		DJ1-PB8
		DJ2-PB9
		DJ3-PB6
		DJ4-PB7
		DJ5-PB4
	蜂鸣器引脚：
		BEEP-PB5
	LED引脚：
		NLED-PB13
  PS2手柄引脚：	
	  PS1-DAT-PA15
	  PS2-CMD-PA14
	  PS6-ATT-PA13
	  PS7-CLK-PA12
	按键引脚：
	  KEY1-PA8 KEY2-PA11
	
	统一总线口： TX3 RX3
	
	主频：72M
	单片机型号：STM32F103C8T6
	
***************************************************************/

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
#include "z_action.h" //动作组执行文件
#include "stm32f10x_iwdg.h"
#include "z_sensor.h"
#include "z_lift.h"
#include "z_fan.h"
#include "car_forward_calibration.h"
#include "z_encoder.h"

/* 2026-12-21: Dual-front quadrature encoder odometry + $FWD:<mm>! closed-loop
 * distance drive (LF=PA0/PA1 TIM2, RF=PA6/PA7 TIM3, wheel diam=80mm).
 * Disables legacy PA0/PA1 line sensor, PA6 lift, PA7 fan, TIM2 PWM servo,
 * TIM3 ultrasonic, and legacy 99:150 straight-line left-pull calibration. */
#define ENCODER_ODOM_MODE 1

#define MODULE "Jibot1-32"

/*
	全局变量定义
*/
//int i;								    //常用的一个临时变量
u8 ai_mode = 0;
u8 psx_buf[9]={0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}; //存储手柄的数据 	
int car_speed = 1000;        //小车速度，范围0~1000

kinematics_t kinematics;

const char *pre_cmd_set_red[PSX_BUTTON_NUM] = {//红灯模式下按键的配置			
	"<PS2_RED01:$LIFT_UP!^$LIFT_STOP!>",		//L2：按住上升，松开停止
	"<PS2_RED02:$LIFT_DOWN!^$LIFT_STOP!>",		//R2：按住下降，松开停止
	"<PS2_RED03:$LIFT_STOP!^$LIFT_STOP!>",		//L1：手动停止
	"<PS2_RED04:$FAN_ON!^$FAN_OFF!>",	//R1：按住转动，松开停止
	"<PS2_RED05:#002P2400T2000!^#002PDST!>",	//RU						  
	"<PS2_RED06:#003P2400T2000!^#003PDST!>",	//RR						  
	"<PS2_RED07:#002P0600T2000!^#002PDST!>",	//RD						  
	"<PS2_RED08:#003P0600T2000!^#003PDST!>",	//RL				
	"<PS2_RED09:$MODE!>",					            //SE    				  
	"<PS2_RED10:$ZPY!^$TZ!>",					        //AL						   
	"<PS2_RED11:$YPY!^$TZ!>",					        //AR						  
	"<PS2_RED12:$DJR!>",					            //ST		
	"<PS2_RED13:#001P0600T2000!^#001PDST!>",	//LU						  
	"<PS2_RED14:#000P0600T2000!^#000PDST!>",	//LR								  
	"<PS2_RED15:#001P2400T2000!^#001PDST!>",	//LD						  
	"<PS2_RED16:#000P2400T2000!^#000PDST!>",	//LL								
};
//绿灯模式下，摇杆会映射到按键，防止影响，去掉绿灯模式功能
/*
const char *pre_cmd_set_grn[PSX_BUTTON_NUM] = {//绿灯模式下按键的配置			
	"<PS2_GRN01:#005P0600T2000!^#005PDST!>",	 //L2						  
	"<PS2_GRN02:#005P2400T2000!^#005PDST!>",	 //R2						  
	"<PS2_GRN03:#004P0600T2000!^#004PDST!>",	 //L1						  
	"<PS2_GRN04:#004P2400T2000!^#004PDST!>",	 //R1			
	"<PS2_GRN05:#002P2400T2000!^#002PDST!>",	 //RU						  
	"<PS2_GRN06:#003P2400T2000!^#003PDST!>",	 //RR						  
	"<PS2_GRN07:#002P0600T2000!^#002PDST!>",	 //RD						  
	"<PS2_GRN08:#003P0600T2000!^#003PDST!>",	 //RL				
	"<PS2_GRN09:$MODE!>",					             //SE    				  
	"<PS2_GRN10:>",					                   //AL						   
	"<PS2_GRN11:>",					                   //AR						  
	"<PS2_GRN12:$DJR!>",					             //ST		
	"<PS2_GRN13:#001P0600T2000!^#001PDST!>",	 //LU						  
	"<PS2_GRN14:#000P0600T2000!^#000PDST!>",	 //LR								  
	"<PS2_GRN15:#001P2400T2000!^#001PDST!>",	 //LD						  
	"<PS2_GRN16:#000P2400T2000!^#000PDST!>",	 //LL								
};*/


/*-------------------------------------------------------------------------------------------------------
*  程序从这里执行				
*  这个启动代码 完成时钟配置 使用外部晶振作为STM32的运行时钟 并倍频到72M
-------------------------------------------------------------------------------------------------------*/

/*-------------------------------------------------------------
功能介绍：运动捡球联合测试状态机 v3
  KEY1按下：小车前进 + 叶轮转动（同步启动）
  再按KEY1：小车停止 + 叶轮停止（同步停止）
  叶轮运行中计数达到20：仅停叶轮并清零单轮计数，小车继续前进
  ball_total：累计总球数，只增不清，仅断电/复位清0
-------------------------------------------------------------*/
void loop_ball_fan_test(void) {
    u32 count = ir_counter_get();

    /* 1. KEY1：启动/停止 整车运动+叶轮 */
    if(key1_pressed()) {
        if(fan_is_on()) {
            fan_off();
            car_run(0, 0, 0, 0);
            pickup_running = 0;   /* 停止运动捡球，避障随之失效 */
            beep_on_times(1, 100);
        } else {
            fan_on();
            car_run(MOVE_PICKUP_SPEED, MOVE_PICKUP_SPEED, MOVE_PICKUP_SPEED, MOVE_PICKUP_SPEED);	//2026-11-23 更正映射后：正值=前进（旧注释"实测正值为后退"是旧映射下的误判）
            pickup_running = 1;   /* 启动运动捡球，避障生效 */
            beep_on_times(2, 100);
        }
    }

    /* 2. 计数达阈值：仅停叶轮并清零单轮计数，小车继续前进避障 */
    if(fan_is_on() && count >= BALL_FAN_TEST_TRIGGER) {
        fan_off();
        beep_on_times(2, 100);
        ir_counter_clear();
    }

    /* 3. 避障：运动捡球进行中，超声波近障自动转向避让 */
    loop_pickup_bizhang();

    (void)ball_total_get();
}

int main(void) {	
	setup_rcc();		  //初始化时钟
	setup_global();		//初始化全局变量
	setup_gpio();		  //初始化IO口
#if !ENCODER_ODOM_MODE
	setup_lift();
	setup_fan();		  //初始化叶轮MOS开关（上电默认关闭）
#endif
	setup_nled();		  //初始化工作指示灯
	setup_beep();		  //初始化定时器
	setup_djio();		  //初始化舵机IO口
	setup_w25q64();		//初始化存储器W25Q64
	setup_ps2();		  //初始化PS2手柄
	setup_uart1();		//初始化串口1 用于下载动作组
	setup_uart3();		//初始化串口3 用于底板总线、蓝牙、lora
	setup_systick();	//初始化滴答时钟，1S增加一次millis()的值
#if !ENCODER_ODOM_MODE
	setup_dj_timer();	//初始化定时器2 处理舵机PWM输出	
#endif
	setup_interrupt();//初始化总中断		
	setup_kinematics(110, 105, 75, 190, &kinematics); //kinematics 90mm 105mm 98mm 150mm
	setup_servo_bias();  //初始化舵机，将偏差代入初始值
	IWDG_Init();       //初始化独立看门狗
	setup_start();		//初始化启动信号
	setup_do_group(); //开机动作
	car_run(0,0,0,0);
#if ENCODER_ODOM_MODE
	setup_encoder();
	encoder_report();
#else
	setup_sensor();
#endif
	
	/*上电自检：全速直通1.2秒，验证叶轮硬件接线。若不转说明接线/极性问题，不是PWM问题*/
#if STRAIGHT_TEST_MODE
	/* straight-line test build: skip the fan burst so the test starts clean and
	   the battery is not loaded by the fan right before the wheels move */
	sprintf((char *)cmd_return, "=== STRAIGHT TEST BUILD: 4 wheels forward, same speed %d, %d ms then stop ===",
	        STRAIGHT_TEST_SPEED, STRAIGHT_TEST_RUN_MS);
	uart1_send_str(cmd_return);
#elif !ENCODER_ODOM_MODE
	fan_full_speed_test(1200);
#endif
	
	while(1) {
		loop_watchdog();	/* 2026-12-07 serial deadman: inert unless $WDG:1! armed */
#if ENCODER_ODOM_MODE
		loop_encoder();
#endif
		if(STRAIGHT_TEST_MODE) {
			loop_straight_test();	/* straight-line test: 4 wheels same speed, 1 s on / 2 s off */
		} else if(WHEEL_TEST_MODE) {
			loop_wheel_test();	//电机自检：四个轮子自动依次转动，用于验证电机功能
		} else {
			/* TEMP TEST: four wheels continuously forward. */
			//car_run(600, 600, 600, 600);	//TEMP:测试时轮子保持静止
			loop_nled();		//循环执行工作指示灯，500ms跳动一次
			loop_uart();		//串口数据接收处理
			loop_action();	//动作组批量执行
			loop_ps2_data();//循环读取PS2手柄数据
			loop_ps2_button();//处理手柄上的按钮
#if !ENCODER_ODOM_MODE
			loop_lift();
				loop_fan();			 //叶轮电机状态机
				#if BALL_FAN_TEST_MODE
					loop_ball_fan_test();	//计球满阈值自动开叶轮
				#endif
#endif
		}
#if !ENCODER_ODOM_MODE
		loop_ultrasonic();		//三路超声波：非阻塞轮询，每100ms触发一次
#endif
	}
}

//--------------------------------------------------------------------------------
/*
	初始化函数实现
*/

void setup_rcc(void) {   //初始化时钟
	tb_rcc_init();	  	   //时钟初始化
}

void setup_global(void) {//初始化全局变量
	tb_global_init();	
}

void setup_gpio(void) {  //初始化IO口
	tb_gpio_init();		    
}

void setup_nled(void) {  //初始化工作指示灯
	nled_init();		
	nled_off();		         //工作指示灯关闭
}

void setup_beep(void) {  //初始化定时器蜂鸣器
	beep_init();		
	beep_off();			       //关闭蜂鸣器
}			
void setup_w25q64(void) {//初始化存储器W25Q64
	u8 i;
	spiFlahsOn(1);
	w25x_init();				   //动作组存储芯片初始化
	w25x_read((u8 *)(&eeprom_info), W25Q64_INFO_ADDR_SAVE_STR, sizeof(eeprom_info));//读取全局变量
	
	if(eeprom_info.version != VERSION) {//判断版本是否是当前版本
		eeprom_info.version = VERSION;		//复制当前版本
		eeprom_info.dj_record_num = 0;		//学习动作组变量赋值0
	}
	
	if(eeprom_info.dj_bias_pwm[DJ_NUM] != FLAG_VERIFY) {
		for(i=0;i<DJ_NUM;i++) {
			eeprom_info.dj_bias_pwm[i] = 0;
		}
		eeprom_info.dj_bias_pwm[DJ_NUM] = FLAG_VERIFY;
	}
	
	for(i=0;i<DJ_NUM;i++) {
		duoji_doing[i].aim = 1500 + eeprom_info.dj_bias_pwm[i];
		duoji_doing[i].cur = 1500 + eeprom_info.dj_bias_pwm[i];
		duoji_doing[i].inc = 0;
	}
	spiFlahsOn(0);
}	

void setup_adc(void) {//初始化ADC采集 使用DMA初始化
	ADC_init();
}

void setup_ps2(void) {//初始化PS2手柄
	PSX_init();	
}

void setup_uart1(void) {
  //串口1初始化
	tb_usart1_init(115200);
	//串口1打开
	uart1_open();
	//串口发送测试字符
	uart1_send_str((u8 *)"uart1 check ok!\r\n");
#if ENCODER_ODOM_MODE
#if USART1_REMAP_PB6_PB7
	uart1_send_str((u8 *)"VISION-ENC-BT 2026-12-25 USART1=PB6/PB7(DJ3/DJ4) diam=80mm LF=PA0/PA1 RF=PA6/PA7 cmds=$FWD/$ENC?/$ENCZ/$ENCC/$STOP+{62B}\r\n");
#else
	uart1_send_str((u8 *)"VISION-ENC 2026-12-21 diam=80mm LF=PA0/PA1 RF=PA6/PA7 equal_fwd=1 cmds=$FWD/$ENC?/$ENCZ/$ENCC/$STOP+{62B}\r\n");
#endif
#else
	uart1_send_str((u8 *)"VISION-JOINT 2026-12-06 fwd=150 turn=150 map LF007 RF009 LR006 RR008 cal=99/150/100/150");
	sprintf((char *)cmd_return, "VISION-JOINT runtime: fwd=%d turn=%d cal=%d/%d/%d/%d",
	        CAR_FORWARD_REFERENCE_SPEED, CAR_VISION_SPEED,
	        CAR_FORWARD_LF_AT_REFERENCE, CAR_FORWARD_RF_AT_REFERENCE,
	        CAR_FORWARD_LR_AT_REFERENCE, CAR_FORWARD_RR_AT_REFERENCE);
	uart1_send_str(cmd_return);
#endif
}
//初始化串口2
void setup_uart2(void) {
	//串口2初始化
	tb_usart2_init(115200);
	//串口2打开
	uart2_open();
	//串口发送测试字符
	uart2_send_str((u8 *)"uart2 check ok!");
}	
//初始化串口3
void setup_uart3(void) {
	//串口3初始化
	tb_usart3_init(115200);
	//串口3打开
	uart3_open();
	//串口发送测试字符
	uart3_send_str((u8 *)"uart3 check ok!");
	//总线输出 复位总线舵机 串口3即为总线串口
	zx_uart_send_str((u8 *)"#255P1500T2000!");
}	
//初始化滴答时钟，1S增加一次millis()的值
void setup_systick(void) {
	//系统滴答时钟初始化	
	SysTick_Int_Init();
}	
//初始化启动信号
void setup_start(void) {
	//蜂鸣器LED 名叫闪烁 示意系统启动
	beep_on();nled_on();tb_delay_ms(100);beep_off();nled_off();tb_delay_ms(100);
	beep_on();nled_on();tb_delay_ms(100);beep_off();nled_off();tb_delay_ms(100);
	beep_on();nled_on();tb_delay_ms(100);beep_off();nled_off();tb_delay_ms(100);
}	


//初始化总中断
void setup_interrupt(void) {
	//总中断打开
	tb_interrupt_open();
}	

/*--------------------------------------------------------------------------------
 * 2026-12-07 SERIAL DEADMAN WATCHDOG (task-5, "dead-man switch").
 *
 * Why: the four bus wheel channels (IDs 007/009/006/008) LATCH the last
 * command, so if the OpenMV hangs or the serial link dies the last $QJ! keeps
 * the car driving. Comparable student robots solve this with a watchdog /
 * deadman. This is the fix for the last un-root-caused safety hole.
 *
 * Constraints satisfied:
 *  1. DISARMED at power-on: wdg_armed is a plain static, zero-initialised by
 *     the startup code, and nothing in this firmware ever arms it on its own.
 *     Tools that only send motion commands (motor_test.py / forward_2s.py /
 *     move_test.py / handset / bench) therefore see zero behaviour change.
 *  2. $ALIVE! is silent: it stores millis() and nothing else -- no beep, no
 *     servo action, no bus frame, no reply.
 *  3. $WDG:1! arms, $WDG:0! disarms (naming documented in
 *     MERGE_REPORT_watchdog_20261207.md).
 *  4. WDG_TIMEOUT_MS = 500 ms (z_main.h); the heartbeat period is designed at
 *     WDG_HEARTBEAT_MS = 200 ms. The OpenMV driver's KEEPALIVE_MS = 1000 only
 *     rate-limits the re-send of a MOTION command; the heartbeat is an
 *     independent command string, so motion semantics are unchanged and the
 *     two do not interact.
 *  5. On timeout: neutral frame (all four wheels -> 1500) + the latched command
 *     is cleared + exactly ONE short beep + one explicit line on USART1 (COM9).
 *
 * The check is driven by millis() (SysTick, 1 ms) from the main loop. It is
 * deliberately NOT the IWDG: the IWDG can only reset the MCU (it cannot stop
 * the wheels) and it is already reloaded every 1 ms by SysTick_Handler().
 *-----------------------------------------------------------------------------------------------*/

/* WDG_TIMEOUT_MS / WDG_HEARTBEAT_MS / WDG_TRIP_BEEP_MS are defined in z_main.h. */
static u8  wdg_armed = 0;         /* power-on default: watchdog OFF */
static u8  wdg_tripped = 0;       /* a timeout fired, we are holding the stop */
static u32 wdg_last_alive_ms = 0; /* millis() of the last $ALIVE! */
static u32 wdg_trip_ms = 0;       /* millis() of the trip / last re-assert */

/* 2026-12-07: shadow copy of the wheel speeds last put on the bus. The bus
   channels latch, so this IS the firmware's view of the "latched command" that
   the watchdog has to clear. car_run() records it, car_latch_clear() erases it
   and re-asserts the neutral frame, and the trip line on COM9 prints it so a
   post-mortem can see which command was outstanding. Pure bookkeeping: car_run()
   emits exactly the same bytes as it did before. */
static int car_latch[4] = {0, 0, 0, 0};
static u8  car_latch_valid = 0;

/* $ALIVE!: refresh the liveness timestamp. Silent by design. */
void wdg_on_alive(void) {
	wdg_last_alive_ms = millis();
	wdg_tripped = 0;               /* a live link clears the failed-safe state */
	return;
}

/* $WDG:1! arm / $WDG:0! disarm. Arming restarts the window from now, so the
   driver has WDG_TIMEOUT_MS to deliver its first heartbeat. */
void wdg_arm(u8 on) {
	wdg_armed = on ? 1 : 0;
	wdg_tripped = 0;
	wdg_last_alive_ms = millis();
	if(wdg_armed) {
		uart1_send_str((u8 *)"WDG armed: timeout 500 ms, heartbeat 200 ms\r\n");
	} else {
		uart1_send_str((u8 *)"WDG disarmed: watchdog off, bench behaviour unchanged\r\n");
	}
	return;
}

/* Called once per main-loop pass (all modes; the STRAIGHT/WHEEL self-test
   branches can never arm it because they never poll the UART). */
void loop_watchdog(void) {
	if(!wdg_armed) {
		return;                    /* constraint 1: zero behaviour change */
	}
	if(wdg_tripped) {
		/* Already failed safe. Re-assert the neutral frame once per watchdog
		   period: a motion command that was still in flight when the link died
		   would otherwise keep the latched channels moving. The audible code is
		   emitted only once, on the trip itself. */
		if((u32)(millis() - wdg_trip_ms) >= WDG_TIMEOUT_MS) {
			wdg_trip_ms = millis();
			car_latch_clear();
		}
		return;
	}
	if((u32)(millis() - wdg_last_alive_ms) >= WDG_TIMEOUT_MS) {
		u8  was_latched = car_latch_valid;
		int lq = car_latch[0], rq = car_latch[1], lh = car_latch[2], rh = car_latch[3];
		wdg_tripped = 1;
		wdg_trip_ms = millis();
		car_latch_clear();         /* 4 wheels -> 1500, latched speeds dropped */
		sprintf((char *)cmd_return, "WDG TRIP: no $ALIVE! for %u ms -> wheels 1500 (latched=%u %d/%d/%d/%d)\r\n",
		        (unsigned)(millis() - wdg_last_alive_ms), (unsigned)was_latched, lq, rq, lh, rh);
		uart1_send_str(cmd_return);
		beep_on_times(1, WDG_TRIP_BEEP_MS);   /* exactly one short beep */
	}
	return;
}
//--------------------------------------------------------------------------------


//--------------------------------------------------------------------------------
/*
	主循环函数实现
*/
//循环执行工作指示灯，500ms跳动一次
void loop_nled(void) {
	static u32 time_count=0;
	static u8 flag = 0;
	if(millis()-time_count > 1000)  {
		time_count = millis();
		if(flag) {
			nled_on();
		} else {
			nled_off();
		}
		flag= ~flag;
	}
}		
//串口数据接收处理
void loop_uart(void) {
	if(uart1_get_ok) {
		if(uart1_mode == 1) {					    //命令模式
			parse_group_cmd(uart_receive_buf);
			parse_cmd(uart_receive_buf);			
		} else if(uart1_mode == 2) {			//单个舵机调试
#if ENCODER_ODOM_MODE
			encoder_cancel_fwd(0);
#endif
			parse_action(uart_receive_buf);
		} else if(uart1_mode == 3) {		  //多路舵机调试
#if ENCODER_ODOM_MODE
			encoder_cancel_fwd(0);
#endif
			parse_action(uart_receive_buf);
		} else if(uart1_mode == 4) {		  //存储模式
			save_action(uart_receive_buf);
		} 
		uart1_mode = 0;
		uart1_get_ok = 0;
		uart1_open();
	}
	return;
}	

//循环读取PS2手柄数据
void loop_ps2_data(void) {
	static u32 systick_ms_bak = 0;
	//每50ms处理1次
	if(millis() - systick_ms_bak < 50) {
		return;
	}
	systick_ms_bak = millis();
	//读写手柄数据
	psx_write_read(psx_buf);
	
#if 0
	//测试手柄数据，1为打开 0为关闭
	sprintf((char *)cmd_return, "0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x,0x%02x\r\n", 
	(int)psx_buf[0], (int)psx_buf[1], (int)psx_buf[2], (int)psx_buf[3],
	(int)psx_buf[4], (int)psx_buf[5], (int)psx_buf[6], (int)psx_buf[7], (int)psx_buf[8]);
	uart1_send_str(cmd_return);
#endif 	
	
	return;
}	
//处理手柄上的按钮
void loop_ps2_button(void) {
	static unsigned char psx_button_bak[2] = {0};

	//对比两次获取的按键值是否相同 ，相同就不处理，不相同则处理
	if((psx_button_bak[0] == psx_buf[3])
	&& (psx_button_bak[1] == psx_buf[4])) {				
	} else {		
		//处理buf3和buf4两个字节，这两个字节存储这手柄16个按键的状态
		parse_psx_buf(psx_buf+3, psx_buf[1]);
		psx_button_bak[0] = psx_buf[3];
		psx_button_bak[1] = psx_buf[4];
	}
	return;
}	



//--------------------------------------------------------------------------------

//软件复位函数，调用后单片机自动复位
void soft_reset(void) {
	/* 2026-12-06: __set_FAULTMASK() is an ARM Compiler intrinsic that this GCC
	   toolchain does not implement (their 2026-12-05 build made the same change).
	   __disable_irq() (cpsid i = PRIMASK) is the equivalent guard for a reset:
	   a system reset clears PRIMASK just like it clears FAULTMASK. */
	__disable_irq();
	NVIC_SystemReset();
}

//处理手柄按键字符，buf为字符数组，mode是指模式 主要是红灯和绿灯模式
void parse_psx_buf(unsigned char *buf, unsigned char mode) {
	u8 i, pos = 0;
	static u16 bak=0xffff, temp, temp2;
	temp = (buf[0]<<8) + buf[1];
	
	if(bak != temp) {
		temp2 = temp;
		temp &= bak;
		for(i=0;i<16;i++) {     //16个按键一次轮询
			if((1<<i) & temp) {
			} else {
				if((1<<i) & bak) {	//press 表示按键按下了
					memset(uart_receive_buf, 0, sizeof(uart_receive_buf));					
					if(mode == PS2_LED_RED){												
						memcpy((char *)uart_receive_buf, (char *)pre_cmd_set_red[i], strlen(pre_cmd_set_red[i]));
						pos = str_contain_str(uart_receive_buf, (u8 *)"^");
						if(pos) uart_receive_buf[pos-1] = '\0';
						if(str_contain_str(uart_receive_buf, (u8 *)"$")) {
							strcpy((char *)cmd_return, (char *)uart_receive_buf+11);
							strcpy((char *)uart_receive_buf, (char *)cmd_return);
							parse_cmd(uart_receive_buf);
							parse_group_cmd(uart_receive_buf);
						} else if(str_contain_str(uart_receive_buf, (u8 *)"#")) {
							strcpy((char *)cmd_return, (char *)uart_receive_buf+11);
							strcpy((char *)uart_receive_buf,(char *) cmd_return);
							parse_action(uart_receive_buf);
						}
					}
					bak = 0xffff;
				} else {//release 表示按键松开了
					memset(uart_receive_buf, 0, sizeof(uart_receive_buf));					
					if(mode == PS2_LED_RED){
						memcpy((char *)uart_receive_buf, (char *)pre_cmd_set_red[i], strlen(pre_cmd_set_red[i]));											
						pos = str_contain_str(uart_receive_buf, (u8 *)"^");
						if(pos) {
							if(str_contain_str(uart_receive_buf+pos, (u8 *)"$")) {
								strcpy((char *)cmd_return, (char *)uart_receive_buf+pos);
								cmd_return[strlen((char *)cmd_return) - 1] = '\0';
								strcpy((char *)uart_receive_buf, (char *)cmd_return);
								parse_cmd(uart_receive_buf);
								parse_group_cmd(uart_receive_buf);
							} else if(str_contain_str(uart_receive_buf+pos, (u8 *)"#")) {
								strcpy((char *)cmd_return, (char *)uart_receive_buf+pos);
								cmd_return[strlen((char *)cmd_return) - 1] = '\0';
								strcpy((char *)uart_receive_buf, (char *)cmd_return);
								parse_action(uart_receive_buf);
							}
						}
					}					
				}
				uart1_send_str(uart_receive_buf);
			}
		}
		bak = temp2;
		//beep_on_times(1,100);
	}	
	return;
}

//命令解析函数
void parse_cmd(u8 *cmd) {
	int pos;
	//int pos, i, index, int1, int2, int3, int4;
	//uart1_send_str(cmd);
	//机械臂智能控制相关指令，
	if(pos = str_contain_str(cmd, (u8 *)"$WAKE!"), pos){
#if ENCODER_ODOM_MODE
		encoder_cancel_fwd(0);
#endif
		ai_mode = 0;
		car_run(0,0,0,0);		
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$QJ!"), pos){
#if ENCODER_ODOM_MODE
		encoder_cancel_fwd(0);
#endif
		car_run(CAR_FORWARD_REFERENCE_SPEED,CAR_FORWARD_REFERENCE_SPEED,CAR_FORWARD_REFERENCE_SPEED,CAR_FORWARD_REFERENCE_SPEED);
		beep_on_times(1,100);		
	}else if(pos = str_contain_str(cmd, (u8 *)"$HT!"), pos){
#if ENCODER_ODOM_MODE
		encoder_cancel_fwd(0);
#endif
		car_run(-CAR_VISION_SPEED,-CAR_VISION_SPEED,-CAR_VISION_SPEED,-CAR_VISION_SPEED);	
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$ZZ!"), pos){
#if ENCODER_ODOM_MODE
		encoder_cancel_fwd(0);
#endif
		car_run(-CAR_VISION_SPEED,CAR_VISION_SPEED,-CAR_VISION_SPEED,CAR_VISION_SPEED);	
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$YZ!"), pos){
#if ENCODER_ODOM_MODE
		encoder_cancel_fwd(0);
#endif
		car_run(CAR_VISION_SPEED,-CAR_VISION_SPEED,CAR_VISION_SPEED,-CAR_VISION_SPEED);	
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$ZPY!"), pos){
		car_run(-CAR_VISION_SPEED,CAR_VISION_SPEED,CAR_VISION_SPEED,-CAR_VISION_SPEED);	
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$YPY!"), pos){
		car_run(CAR_VISION_SPEED,-CAR_VISION_SPEED,-CAR_VISION_SPEED,CAR_VISION_SPEED);	
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$TZ!"), pos){
#if ENCODER_ODOM_MODE
		encoder_cancel_fwd(0);
#endif
		ai_mode = 0;
		car_run(0,0,0,0);
		beep_on_times(1,100);		
	}else if(pos = str_contain_str(cmd, (u8 *)"$DJR!"), pos){
		ai_mode = 0;
		car_run(0,0,0,0);
		beep_on_times(1,100);		
	}else if(pos = str_contain_str(cmd, (u8 *)"$LIFT!"), pos){
		lift_request();
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$LIFT_UP!"), pos){
		lift_manual_up();
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$LIFT_DOWN!"), pos){
		lift_manual_down();
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$LIFT_STOP!"), pos){
		lift_manual_stop();
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$FAN_ON!"), pos){
		fan_on();
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$FAN_OFF!"), pos){
		fan_off();
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$FAN_TEST!"), pos){
		fan_test_pulse(FAN_TEST_PULSE_MS);
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$FW!"), pos){
	  zx_uart_send_str((u8 *)"#255P1500T1000!");
		beep_on_times(1,100);		
	}else if(pos = str_contain_str(cmd, (u8 *)"$QS!"), pos){
	  zx_uart_send_str((u8 *)"#000P1500T1000!#001P2150T1000!#002P2300T1000!#003P1000T1000!#004P1500T1000!");
		beep_on_times(1,100);		
	}else if(pos = str_contain_str(cmd, (u8 *)"$MODE!"), pos){
		ai_mode++;
		if(ai_mode > 2) {
			ai_mode = 0;
			car_run(0,0,0,0);
		}
		beep_on_times(ai_mode,100);
		//sprintf(cmd_return, "mode = %d", ai_mode);
		//uart1_send_str(cmd_return);
	}else if(pos = str_contain_str(cmd, (u8 *)"$XJBZ!"), pos){
		ai_mode = 1;
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$ZYBZ!"), pos){
		ai_mode = 2;
	  zx_uart_send_str((u8 *)"#000P1500T1000!#001P2150T1000!#002P2300T1000!#003P1000T1000!#004P1500T1000!");
		beep_on_times(1,100);
	}else if(pos = str_contain_str(cmd, (u8 *)"$ALIVE!"), pos){
		/* 2026-12-07 deadman heartbeat: silent, refreshes the timestamp only.
		   No beep, no servo, no bus frame, no reply (constraint 2). */
		wdg_on_alive();
	}else if(pos = str_contain_str(cmd, (u8 *)"$WDG:1!"), pos){
		wdg_arm(1);              /* arm: only now may the watchdog stop the car */
	}else if(pos = str_contain_str(cmd, (u8 *)"$WDG:0!"), pos){
		wdg_arm(0);              /* disarm: back to plain latched behaviour */
#if ENCODER_ODOM_MODE
	}else if(encoder_handle_cmd((const char *)cmd)){
		/* handled by z_encoder.c ($FWD:/$ENC?!/$ENCZ!/$ENCC:/$STOP!) */
#endif
	}
}

int kinematics_move(float x, float y, float z, int time) {
	int i,j, min = 0, flag = 0;
	
	if(y < 0)return 0;
	
	//寻找最佳角度
	flag = 0;
	for(i=0;i>=-135;i--) {
		if(0 == kinematics_analysis(x,y,z,i,&kinematics)){
			if(i<min)min = i;
			flag = 1;
		}
	}
	
	//用3号舵机与水平最大的夹角作为最佳值
	if(flag) {
		kinematics_analysis(x,y,z,min,&kinematics);
		for(j=0;j<4;j++) {
			set_servo(j, kinematics.servo_pwm[j], time);
		}
		return 1;
	}
	
	return 0;
}

//处理小车电机摇杆控制
void loop_ps2_car(void) {
	static int car_left, car_right, car_left_bak, car_right_bak;
	
	if(psx_buf[1] != PS2_LED_RED)return;
	
	if(abs_int(127 - psx_buf[8]) < 5 )psx_buf[8] = 127;
	if(abs_int(127 - psx_buf[6]) < 5 )psx_buf[6] = 127;
	
	//总线马达设置	
	car_left = (127 - psx_buf[8]) * 8;
	car_right = (127 - psx_buf[6]) * 8;
	
	if(abs_int(car_left) < 100)car_left = 0;
	if(car_left > 1000)car_left = 1000;
	if(car_left < -1000)car_left = -1000;
	
	if(abs_int(car_right) < 100)car_right = 0;
	if(car_right > 1000)car_right = 1000;
	if(car_right < -1000)car_right = -1000;

	if(car_left != car_left_bak || car_right != car_right_bak) {
		//uart1_send_str((u8*)"ps2:");
		car_run(car_left, car_right, car_left, car_right);
		car_left_bak = car_left;
		car_right_bak = car_right;
	}
}

/*************************************************************
功能介绍：发送串口指令控制电机转动
函数参数：左前轮速度，右前轮速度，左后轮速度，右后轮速度，范围：-1000~1000， 负值反转，正值正转
返回值：  无  
*************************************************************/
void car_run(int speedlq, int speedrq, int speedlh, int speedrh) {
	/* 2026-11-23 实测更正（依据：队友交接包 基础运动控制_队友测试包_20261123，
	   该包已在实车上跑通四轮同向正反转）。
	   总线 ID 与物理轮位不是 006/007/008/009 = 左前/右前/左后/右后 —— 
	   重新装配后实测为：左前=007  右前=009  左后=006  右后=008。
	   前进极性也不统一：#006/#007/#009 用 P1700 前进，#008 用 P1300 前进。
	   旧写法（006+lq, 007-rq, 008+lh, 009-rh）把"左=正向、右=反向"当规则，
	   实际给四个轮子灌进了互相矛盾的方向：四轮同向指令下发出去的是
	   "两正两反" ⇒ 车必然打转、不可能直走（这也解释了"没有直走而是向右转"）。
	   自检里"只转 右前轮(ID 007)"那一步其实转的是左前，右前一直停在中位
	   ⇒ 当时看到的就是"右上角的轮胎不转"。 */
	/* 2026-12-06, adopted from the 2026-12-05 collaborator build: four equal
	   positive arguments mean "straight forward", so apply the road-measured
	   wheel ratio (LF 99 / RF 150 / LR 100 / RR 150 at reference 150) here, at
	   the single motor-command boundary. Asymmetric commands (turns, strafes,
	   stops, reverse) stay untouched. */
#if !ENCODER_ODOM_MODE
	if(speedlq > 0 && speedlq == speedrq && speedlq == speedlh && speedlq == speedrh) {
		car_wheel_speeds_t calibrated = car_forward_calibration_apply(speedlq);
		speedlq = calibrated.lf;
		speedrq = calibrated.rf;
		speedlh = calibrated.lr;
		speedrh = calibrated.rr;
	}
#endif
	/* 2026-12-07: record what is being latched on the bus channels. No effect on
	   the emitted frame; used by car_latch_clear() when the deadman fires. */
	car_latch[0] = speedlq;
	car_latch[1] = speedrq;
	car_latch[2] = speedlh;
	car_latch[3] = speedrh;
	car_latch_valid = (speedlq != 0 || speedrq != 0 || speedlh != 0 || speedrh != 0) ? 1 : 0;
	/* 参数：左前、右前、左后、右后；正值 = 该轮向前 */	
	sprintf((char *)cmd_return, "{#007P%04dT0000!#009P%04dT0000!#006P%04dT0000!#008P%04dT0000!}", (int)(1500+speedlq), (int)(1500+speedrq), (int)(1500+speedlh), (int)(1500-speedrh));
	zx_uart_send_str(cmd_return);
	return;
}

/* 2026-12-07 deadman helper: drop the latched wheel speeds and force the
   neutral frame on all four channels. Idempotent, and it emits exactly the same
   stop frame car_run(0,0,0,0) has always emitted. */
void car_latch_clear(void) {
	car_latch[0] = 0;
	car_latch[1] = 0;
	car_latch[2] = 0;
	car_latch[3] = 0;
	car_latch_valid = 0;
	car_run(0, 0, 0, 0);       /* neutral frame on 007/009/006/008 */
	return;
}

//传感器功能
void loop_sensor(){
	if(ai_mode == 1){
		zhineng_xunji();
	}else if (ai_mode == 2){
		ziyou_bizhang();
	}
}

/*************************************************************
功能介绍：轮子自检——上电后自动循环驱动四个麦轮电机，用于验证电机功能
         前4步：四个轮子一起“正转->停->反转->停”
         之后每次只让一个轮子转，依次是 左前(007) 右前(009) 左后(006) 右后(008)
说明：把 z_main.h 里的 WHEEL_TEST_MODE 改成 0，即可关闭自检、恢复出厂(手柄/循迹)功能
*************************************************************/
/*************************************************************
Function: straight-line acceptance test (user request 2026-11-23).
  phase 0: all four wheels FORWARD at the SAME speed for STRAIGHT_TEST_RUN_MS (1 s)
  phase 1: all four wheels STOP for STRAIGHT_TEST_REST_MS (2 s), then repeat
Both left/right and front/rear get the same numeric speed; the wheel-ID mapping,
including the #008 inverted polarity, is done inside car_run().
Set STRAIGHT_TEST_MODE to 0 in z_main.h to get the normal firmware back.
*************************************************************/
void loop_straight_test(void) {
	static u8  phase  = 0;
	static u32 t0     = 0;
	static u32 ms_bak = 0;

	if(phase == 2) return;			/* already finished: stay stopped until reset */

	if(phase == 0) {				/* wait a moment so the operator is ready */
		if(t0 == 0) t0 = millis();
		if(millis() - t0 < STRAIGHT_TEST_START_DELAY_MS) return;
		uart1_send_str((u8 *)"STRAIGHT TEST: 4 wheels forward, same speed");
		car_run(STRAIGHT_TEST_SPEED, STRAIGHT_TEST_SPEED, STRAIGHT_TEST_SPEED, STRAIGHT_TEST_SPEED);
		ms_bak = millis();
		phase = 1;
		return;
	}

	if(millis() - ms_bak < STRAIGHT_TEST_RUN_MS) return;	/* run exactly 1 s */
	car_run(0, 0, 0, 0);
	uart1_send_str((u8 *)"STRAIGHT TEST: stop - press reset to run again");
	phase = 2;
}

void loop_wheel_test(void) {
	static u8  step   = 0;
	static u32 ms_bak = 0;

	if(millis() - ms_bak < 1200) return;	//每1.2秒切换一个状态
	ms_bak = millis();

	switch(step) {
		/* ---------------- 四个轮子一起动 ---------------- */
		case 0: car_run( WHEEL_TEST_SPEED,  WHEEL_TEST_SPEED,  WHEEL_TEST_SPEED,  WHEEL_TEST_SPEED); break;	//四轮正转
		case 1: car_run(0, 0, 0, 0); break;				//停
		case 2: car_run(-WHEEL_TEST_SPEED, -WHEEL_TEST_SPEED, -WHEEL_TEST_SPEED, -WHEEL_TEST_SPEED); break;	//四轮反转
		case 3: car_run(0, 0, 0, 0); break;				//停
		/* ------------- 每次只转一个轮子，确认每个电机 ------------- */
		case 4:  car_run( WHEEL_TEST_SPEED, 0, 0, 0); break;	//只转 左前轮(ID 007)
		case 5:  car_run(0, 0, 0, 0); break;				//停
		case 6:  car_run(0,  WHEEL_TEST_SPEED, 0, 0); break;	//只转 右前轮(ID 009)
		case 7:  car_run(0, 0, 0, 0); break;				//停
		case 8:  car_run(0, 0,  WHEEL_TEST_SPEED, 0); break;	//只转 左后轮(ID 006)
		case 9:  car_run(0, 0, 0, 0); break;				//停
		case 10: car_run(0, 0, 0,  WHEEL_TEST_SPEED); break;	//只转 右后轮(ID 008)
		case 11: car_run(0, 0, 0, 0); break;				//停
	}
	step = (step + 1) % 12;		//共12个状态，循环往复
}

