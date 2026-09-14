#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include "robot_control.h"

/* 麦克纳姆轮 — 4个独立电机
 *
 * 布局（俯视图）：
 *     FL  ┌────┐  FR
 *        ╱      ╲
 *        ╲      ╱
 *     RL  └────┘  RR
 *
 * FL: 前左  — 45° 辊轮方向 ↙
 * FR: 前右  — 45° 辊轮方向 ↘
 * RL: 后左  — 45° 辊轮方向 ↖
 * RR: 后右  — 45° 辊轮方向 ↗
 */

void    Motor_Init(void);
void    Motor_SetSpeed(int16_t fl, int16_t fr, int16_t rl, int16_t rr);
void    Motor_SetCollector(bool on);
void    Motor_Stop(void);
void    Motor_ApplyCommand(const MotorCommand_t *cmd);

#endif /* MOTOR_CONTROL_H */
