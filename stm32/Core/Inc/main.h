#ifndef MAIN_H
#define MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* ========== Includes ========== */
#include "stm32f1xx_hal.h"   /* TODO: 替换为实际芯片系列头文件 */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

/* ========== 系统配置 ========== */
#define MAIN_LOOP_DELAY_MS      10      /* 主循环间隔 10ms (100Hz) */
#define UART_RX_BUF_SIZE        1       /* 单字节中断接收 */

/* ========== 引脚定义（待填） ========== */
/* 请根据实际接线填入 */

/* --- 电机 PWM 引脚 --- */
#define MOTOR_FL_PIN            GPIO_PIN_0      /* TODO */
#define MOTOR_FR_PIN            GPIO_PIN_1      /* TODO */
#define MOTOR_RL_PIN            GPIO_PIN_2      /* TODO */
#define MOTOR_RR_PIN            GPIO_PIN_3      /* TODO */
#define MOTOR_PORT              GPIOA           /* TODO */

/* --- 电机方向引脚 --- */
#define DIR_FL_PIN              GPIO_PIN_4      /* TODO */
#define DIR_FR_PIN              GPIO_PIN_5      /* TODO */
#define DIR_RL_PIN              GPIO_PIN_6      /* TODO */
#define DIR_RR_PIN              GPIO_PIN_7      /* TODO */
#define DIR_PORT                GPIOB           /* TODO */

/* --- UART --- */
#define UART_HANDLE             huart1          /* TODO: 替换为实际句柄 */

/* --- 避障传感器 --- */
#define OBSTACLE_PIN            GPIO_PIN_8      /* TODO */
#define OBSTACLE_PORT           GPIOB           /* TODO */

/* --- 收集机构 --- */
#define COLLECTOR_PIN           GPIO_PIN_9      /* TODO */
#define COLLECTOR_PORT          GPIOB           /* TODO */

/* ========== 外部函数声明 ========== */
void UART_OnByteReceived(uint8_t byte);
void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* MAIN_H */
