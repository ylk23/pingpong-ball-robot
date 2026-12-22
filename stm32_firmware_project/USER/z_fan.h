#ifndef __Z_FAN_H__
#define __Z_FAN_H__

#include "stm32f10x_conf.h"
#include "z_type.h"

/* Reserved control channel: KPZ32 S6 pin 3 = PA7 by default. */
#define FAN_USE_GPIOA_PA7 1

#if FAN_USE_GPIOA_PA7
#define FAN_CONTROL_PORT GPIOA
#define FAN_CONTROL_PIN GPIO_Pin_7
#define FAN_CONTROL_WRITE(level) gpioA_pin_set(7, (level))
#else
/* Add another channel here after confirming wiring. */
#error "Fan control channel is not configured"
#endif

/* Driver input polarity: 1 = active-high, 0 = active-low. */
#define FAN_ACTIVE_HIGH 1

#if FAN_ACTIVE_HIGH
#define FAN_ACTIVE_LEVEL 1
#else
#define FAN_ACTIVE_LEVEL 0
#endif

#define FAN_INACTIVE_LEVEL (1 - FAN_ACTIVE_LEVEL)
#define FAN_CONTROL_ON() FAN_CONTROL_WRITE(FAN_ACTIVE_LEVEL)
#define FAN_CONTROL_OFF() FAN_CONTROL_WRITE(FAN_INACTIVE_LEVEL)

#define FAN_TEST_PULSE_MS 1500

/* 叶轮PWM占空比：0~100(%)。过热/过快就调小，建议从60%起步测试 */
#define FAN_PWM_DUTY_DEFAULT 20	/* 调到20% */
#define FAN_KICK_MS 300		/* 启动全速直通时长(ms)，确保MOS导通并起步 */

void setup_fan(void);
void loop_fan(void);
void fan_on(void);
void fan_off(void);
u8 fan_is_on(void);
void fan_test_pulse(u32 duration_ms);
void fan_full_speed_test(u32 duration_ms);	/*全速直通硬件验证*/

#endif
