#ifndef __MAIN_H__
#define __MAIN_H__

#include "stm32f10x_conf.h"


/*
	宏定义数据
*/
#define VERSION				  20220728	//版本定义
#define ACTION_USE_ROM	0			   //1:动作组使用内部数组动作组	0:动作组使用上位机下载动作组
#define CYCLE 				  1000		//PWM模块周期
#define PS2_LED_RED  		0x73		//PS2手柄红灯模式
#define PS2_LED_GRN  		0x41		//PS2手柄绿灯模式
#define PSX_BUTTON_NUM 	16			//手柄按键数目
#define PS2_MAX_LEN 		64			//手柄命令最大字节数
/* 2026-12-06 SYMBOL CONFLICT RESOLUTION (joint-debug build):
   src/z_action.h already defines ACTION_SIZE / W25Q64_INFO_ADDR_SAVE_STR /
   FLAG_VERIFY for the same action-group storage. The vendor tree had both
   copies, which raised redefinition warnings and - worse - let different
   translation units see different values for the EEPROM address and the
   verify flag (writer and reader must agree). src/z_action.h is now the
   single definition; the effective values are ACTION_SIZE=256,
   W25Q64_INFO_ADDR_SAVE_STR=0x7FF000, FLAG_VERIFY=0x38, which is what the
   currently flashed Carbot-32 build resolved to (z_action.h was always
   included last). Do not re-add these here. */

/*-------------------------------------------------------------
	轮子自检开关（用于单独测试电机功能）
	1：上电后不执行出厂的手柄/循迹功能，主循环里自动依次驱动四个麦轮电机
	   正转->停->反转->停，循环往复
	0：关闭自检，恢复出厂原有功能
-------------------------------------------------------------*/
#define BALL_FAN_TEST_MODE   0
#define BALL_FAN_TEST_TRIGGER 20	//计数达到20球后自动停叶轮并清零单轮计数
#define MOVE_PICKUP_SPEED   400	//运动捡球时小车前进速度，范围0~1000
/*-------------------------------------------------------------
	CAR_VISION_SPEED (2026-12-06, deliberate and reversible):
	The OpenMV driver only ever sends relative direction commands, and a
	1000-offset turn next to a 150-offset forward would be violent, so every
	OpenMV-facing motion command ($QJ!/$HT!/$ZZ!/$YZ!/$ZPY!/$YPY!) uses this
	gentle speed. $QJ! deliberately uses CAR_FORWARD_REFERENCE_SPEED instead,
	because car_run() applies the road-measured wheel ratio at that operating
	point only.
	MEASURED FACT about the handset (do not repeat the old assumption): the PS2
	joystick path loop_ps2_car() does NOT use car_speed, it builds its own
	0..1000 amplitude from the stick and is commented out in main() anyway; the
	handset BUTTON commands (RED10/RED11 = $ZPY!/$YPY!) are dispatched through
	the same parse_cmd() strings as the OpenMV, so those two buttons now run at
	CAR_VISION_SPEED too. car_speed = 1000 is therefore unreferenced in this
	build (--gc-sections drops the variable). To make a specific command fast
	again, change that one call site back to car_speed.
-------------------------------------------------------------*/
#define CAR_VISION_SPEED     150
#define WHEEL_TEST_MODE      0

/*-------------------------------------------------------------
	STRAIGHT-LINE ACCEPTANCE TEST (user request, 2026-11-23):
	all four wheels run forward at the SAME speed for 1 s, then stop 2 s, repeat.
	1 = enabled (the main loop skips handset / ball-fan / tracking logic)
	0 = disabled, back to the normal firmware behaviour
-------------------------------------------------------------*/
#define STRAIGHT_TEST_MODE     0
#define STRAIGHT_TEST_SPEED    600	/* identical value on all four wheels, 0~1000 */
#define STRAIGHT_TEST_RUN_MS   1000	/* forward time  */
#define STRAIGHT_TEST_START_DELAY_MS 1500	/* settle time after boot before the test starts */
#define WHEEL_TEST_SPEED	600		//自检速度，范围 -1000~1000


/*-------------------------------------------------------------
	2026-12-07 SERIAL DEADMAN WATCHDOG (task-5, "dead-man switch").
	Why: the four bus wheel channels LATCH the last motion command, so if the
	OpenMV hangs or the serial link dies, the last $QJ! keeps the car driving.
	DISARMED at power-on (constraint 1), so every existing tool (motor_test.py /
	forward_2s.py / move_test.py / handset / bench) behaves exactly as before.
	Commands (documented in MERGE_REPORT_watchdog_20261207.md):
	  $ALIVE!  silent heartbeat: refreshes the liveness timestamp only
	           (no beep, no servo, no bus frame, no reply)
	  $WDG:1!  arm the watchdog          $WDG:0!  disarm it
	Timeout WDG_TIMEOUT_MS = 500 ms, OpenMV heartbeat period 200 ms.
	This does NOT interact with the driver's KEEPALIVE_MS = 1000: that constant
	only rate-limits the re-send of a MOTION command on its own command string;
	the heartbeat is a separate command and leaves motion semantics untouched.
-------------------------------------------------------------*/
#define WDG_TIMEOUT_MS       500U	/* ms without $ALIVE! => fail safe */
#define WDG_HEARTBEAT_MS     200U	/* OpenMV-side heartbeat period (design) */
#define WDG_TRIP_BEEP_MS     100	/* exactly one short beep on a trip */

/* W25Q64_INFO_ADDR_SAVE_STR: defined in src/z_action.h (see the note above). */
#include "z_action.h"   /* pull in the single storage-layout definition */

/*
	初始化函数声明
*/

void setup_rcc(void);     //初始化时钟
void setup_global(void);  //初始化全局变量		
void setup_gpio(void);    //初始化IO口			
void setup_nled(void);    //初始化工作指示灯
void setup_beep(void);	  //初始化蜂鸣器		
void setup_djio(void);	  //初始化舵机IO口
void setup_w25q64(void);	//初始化存储器W25Q64
void setup_ps2(void);      //初始化PS2手柄
void setup_uart1(void);	  //初始化串口1
void setup_uart2(void);	  //初始化串口2
void setup_uart3(void);	  //初始化串口3
void setup_systick(void);	//初始化滴答时钟，1S增加一次systick_ms的值
void setup_start(void);		//初始化启动信号
void setup_interrupt(void);//初始化总中断
/*
	主循环函数声明
*/
void loop_nled(void);	        //循环执行工作指示灯，500ms跳动一次	
void loop_uart(void);	        //串口数据接收处理
void loop_action(void);	        //动作组批量执行
void loop_bt_once(void);	    //蓝牙修改波特率和名称	
void loop_ps2_data(void);	    //循环读取PS2手柄数据
void loop_ps2_button(void);	    //处理手柄上的按钮
void loop_ps2_car(void);    //处理小车电机摇杆控制
void loop_vol_warning(void);    //处理低压报警
void loop_inc(void);			//循环处理增量
void loop_sensor(void);
void loop_wheel_test(void);
void loop_straight_test(void);	/* one-shot: 4 wheels same speed forward for 1 s, then stop */	//轮子自检：四个电机依次正反转，用于测试电机功能
void loop_ball_fan_test(void);	//计球+叶轮联合测试

void soft_reset(void);					               //软件复位

void parse_psx_buf(u8 *buf, u8 mode);     	   //手柄按键解析子函数
void parse_cmd(u8 *cmd);			            	   //命令解析
void car_run(int speedlq, int speedrq, int speedlh, int speedrh);  
int kinematics_move(float x, float y, float z, int time);//逆运动学转动

/* 2026-12-07 serial deadman watchdog (see the WDG_* macros above). */
void loop_watchdog(void);   //main-loop check; inert unless armed
void wdg_on_alive(void);    //$ALIVE! handler: refresh the timestamp only
void wdg_arm(u8 on);        //$WDG:1! arm / $WDG:0! disarm
void car_latch_clear(void); //neutral frame + drop the latched wheel speeds


#endif

