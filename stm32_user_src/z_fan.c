#include "z_fan.h"
#include "z_gpio.h"
#include "z_global.h"
#include "z_timer.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"

static u8 fan_running = 0;
static u8 fan_pulse_active = 0;
static u32 fan_pulse_tick = 0;
static u32 fan_pulse_duration = 0;

/* ============================================================
   叶轮PWM调速 v3：SysTick/millis软件PWM（不依赖任何硬件定时器中断）
   PWM周期20ms(50Hz)，占空比 = FAN_PWM_DUTY_DEFAULT%。
   启动先全速FAN_KICK_MS毫秒，再进入PWM。
   全部逻辑在loop_fan()主循环里完成，与直通版同样的执行路径，
   稳定性与直通开关完全一致。
   ============================================================ */
static u8 fan_kick_active = 0;
static u32 fan_kick_tick = 0;
static u32 fan_pwm_phase = 0;   /* PWM相位，0~19 ms */

void setup_fan(void) {
 GPIO_InitTypeDef GPIO_InitStructure;
 RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
 GPIO_InitStructure.GPIO_Pin = FAN_CONTROL_PIN;
 GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
 GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
 GPIO_Init(FAN_CONTROL_PORT, &GPIO_InitStructure);
 fan_off();
}

void fan_on(void) {
 /* 启动踢一脚：全速直通 */
 FAN_CONTROL_ON();
 fan_kick_active = 1;
 fan_kick_tick = millis();
 fan_pwm_phase = 0;
 fan_running = 1;
}

void fan_off(void) {
 FAN_CONTROL_OFF();
 fan_kick_active = 0;
 fan_running = 0;
 fan_pulse_active = 0;
}

u8 fan_is_on(void) {
 return fan_running;
}

void fan_test_pulse(u32 duration_ms) {
 fan_on();
 fan_pulse_active = 1;
 fan_pulse_tick = millis();
 fan_pulse_duration = duration_ms;
}

void fan_full_speed_test(u32 duration_ms) {
 fan_on();
 fan_pulse_active = 1;
 fan_pulse_tick = millis();
 fan_pulse_duration = duration_ms;
}

void loop_fan(void) {
 u32 now = millis();

 /* 启动踢一脚：全速直通FAN_KICK_MS毫秒 */
 if(fan_kick_active) {
     if((now - fan_kick_tick) >= FAN_KICK_MS) {
         fan_kick_active = 0;
         fan_pwm_phase = 0;
     }
     /* 踢一脚期间保持高电平 */
     FAN_CONTROL_ON();
 } else if(fan_running) {
     /* PWM阶段：周期20ms，高电平 = duty * 20 / 100 毫秒 */
     u32 phase = (now - fan_kick_tick) % 20;
     if(phase < (FAN_PWM_DUTY_DEFAULT * 20UL / 100UL)) {
         FAN_CONTROL_ON();
     } else {
         FAN_CONTROL_OFF();
     }
 }

 if(fan_pulse_active && (now - fan_pulse_tick) >= fan_pulse_duration) {
 fan_off();
 }
}