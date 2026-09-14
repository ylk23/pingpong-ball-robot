#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include "robot_control.h"

/* 电机抽象接口
 * 
 * 此文件封装了具体的 HAL 调用，在 CubeMX 生成代码后，
 * 只需要在此文件内部实现底层 PWM/GPIO 配置即可。
 * 上层 robot_control.c 完全不感知具体硬件。
 */

void    Motor_Init(void);
void    Motor_SetSpeed(int16_t left_speed, int16_t right_speed);
void    Motor_SetCollector(bool on);
void    Motor_Stop(void);
void    Motor_ApplyCommand(const MotorCommand_t *cmd);

#endif /* MOTOR_CONTROL_H */
