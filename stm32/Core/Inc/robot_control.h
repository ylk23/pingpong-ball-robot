#ifndef ROBOT_CONTROL_H
#define ROBOT_CONTROL_H

#include <stdint.h>
#include <stdbool.h>
#include "uart_protocol.h"

/* 机器人状态 */
typedef enum {
    ROBOT_SEARCH = 0,       /* 未检测到球，原地旋转搜索 */
    ROBOT_ALIGN,            /* 检测到球，左右/横向对准 */
    ROBOT_APPROACH,         /* 对准后前进接近 */
    ROBOT_COLLECT,          /* 到达球附近，启动收集 */
    ROBOT_COMM_LOST,        /* 通信中断，停车等待 */
    ROBOT_OBSTACLE          /* 避障中 */
} RobotState_t;

/* 运动指令 — 麦克纳姆轮四轮独立控制
 *
 * 布局（俯视图）：
 *     FL  ┌────┐  FR
 *        ╱      ╲
 *        ╲      ╱
 *     RL  └────┘  RR
 */
typedef struct {
    int16_t fl_speed;       /* 前左轮 */
    int16_t fr_speed;       /* 前右轮 */
    int16_t rl_speed;       /* 后左轮 */
    int16_t rr_speed;       /* 后右轮 */
    bool    collector_on;   /* 收集机构 */
} MotorCommand_t;

/* 控制参数（可调） */
typedef struct {
    uint16_t align_threshold;   /* cx 偏差阈值，<此值认为已对准 */
    uint16_t area_approach;     /* 面积 > 此值认为已到达球前 */
    int16_t  search_speed;      /* 搜索时旋转速度 */
    int16_t  align_speed;       /* 对准时横向移动速度 */
    int16_t  approach_speed;    /* 前进速度 */
} RobotConfig_t;

/* 机器人控制器 */
typedef struct {
    RobotState_t    state;
    RobotConfig_t   config;
    BallData_t      ball;
    uint32_t        state_change_tick;
} RobotController_t;

/* API */
void    Robot_Init(RobotController_t *ctrl, const RobotConfig_t *config);
void    Robot_SetBallData(RobotController_t *ctrl, const BallData_t *ball);
void    Robot_Update(RobotController_t *ctrl, uint32_t tick_ms, bool obstacle_detected);
void    Robot_GetCommand(const RobotController_t *ctrl, MotorCommand_t *cmd);
const char* Robot_StateName(RobotState_t state);

#endif /* ROBOT_CONTROL_H */
