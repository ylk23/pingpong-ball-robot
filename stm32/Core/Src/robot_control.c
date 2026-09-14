#include "robot_control.h"

/* 默认控制参数 */
static const RobotConfig_t DEFAULT_CONFIG = {
    .align_threshold   = 20,       /* cx 偏差 < 20 认为已居中 */
    .area_approach     = 2000,     /* 面积 > 2000 认为足够近 */
    .search_speed      = 300,      /* 搜索旋转速度 */
    .align_speed       = 250,      /* 对准横移速度 */
    .approach_speed    = 400       /* 前进速度 */
};

void Robot_Init(RobotController_t *ctrl, const RobotConfig_t *config)
{
    ctrl->state = ROBOT_SEARCH;
    ctrl->state_change_tick = 0;

    if (config)
        ctrl->config = *config;
    else
        ctrl->config = DEFAULT_CONFIG;
}

void Robot_SetBallData(RobotController_t *ctrl, const BallData_t *ball)
{
    ctrl->ball = *ball;
}

static void change_state(RobotController_t *ctrl, RobotState_t new_state, uint32_t tick_ms)
{
    ctrl->state = new_state;
    ctrl->state_change_tick = tick_ms;
}

void Robot_Update(RobotController_t *ctrl, uint32_t tick_ms, bool obstacle_detected)
{
    /* 1. 优先级最高：通信中断 */
    if (UART_Protocol_IsTimeout(NULL, tick_ms)) {
        if (ctrl->state != ROBOT_COMM_LOST)
            change_state(ctrl, ROBOT_COMM_LOST, tick_ms);
        return;
    }

    /* 2. 优先级其次：避障 */
    if (obstacle_detected) {
        if (ctrl->state != ROBOT_OBSTACLE)
            change_state(ctrl, ROBOT_OBSTACLE, tick_ms);
        return;
    }

    /* 3. 正常状态机 */
    switch (ctrl->state)
    {
    case ROBOT_SEARCH:
        if (ctrl->ball.valid && ctrl->ball.status == 1)
            change_state(ctrl, ROBOT_ALIGN, tick_ms);
        break;

    case ROBOT_ALIGN:
        if (!ctrl->ball.valid || ctrl->ball.status == 0) {
            change_state(ctrl, ROBOT_SEARCH, tick_ms);
        } else if (ctrl->ball.area >= ctrl->config.area_approach) {
            change_state(ctrl, ROBOT_COLLECT, tick_ms);
        }
        break;

    case ROBOT_APPROACH:
        if (!ctrl->ball.valid || ctrl->ball.status == 0) {
            change_state(ctrl, ROBOT_SEARCH, tick_ms);
        } else if (ctrl->ball.area >= ctrl->config.area_approach) {
            change_state(ctrl, ROBOT_COLLECT, tick_ms);
        }
        break;

    case ROBOT_COLLECT:
        /* 收集完成后由外部重置状态 */
        break;

    case ROBOT_COMM_LOST:
        if (ctrl->ball.valid) {
            if (ctrl->ball.status == 1)
                change_state(ctrl, ROBOT_ALIGN, tick_ms);
            else
                change_state(ctrl, ROBOT_SEARCH, tick_ms);
        }
        break;

    case ROBOT_OBSTACLE:
        change_state(ctrl, ROBOT_SEARCH, tick_ms);
        break;
    }
}

/* ============================================================
 * 麦克纳姆轮运动学
 *
 * 四个轮子的速度由三个运动分量合成:
 *   FL =  Vx + Vy + Wz
 *   FR =  Vx - Vy - Wz
 *   RL =  Vx - Vy + Wz
 *   RR =  Vx + Vy - Wz
 *
 *   Vx: 前后速度 (+前进)
 *   Vy: 左右速度 (+右移)
 *   Wz: 旋转速度 (+顺时针)
 * ============================================================ */

static void mecanum_calc(int16_t vx, int16_t vy, int16_t wz, MotorCommand_t *cmd)
{
    cmd->fl_speed =  vx + vy + wz;
    cmd->fr_speed =  vx - vy - wz;
    cmd->rl_speed =  vx - vy + wz;
    cmd->rr_speed =  vx + vy - wz;
}

void Robot_GetCommand(const RobotController_t *ctrl, MotorCommand_t *cmd)
{
    cmd->fl_speed = 0;
    cmd->fr_speed = 0;
    cmd->rl_speed = 0;
    cmd->rr_speed = 0;
    cmd->collector_on = false;

    switch (ctrl->state)
    {
    case ROBOT_SEARCH:
        /* 原地旋转搜索 (Vx=0, Vy=0, Wz=search_speed) */
        mecanum_calc(0, 0, ctrl->config.search_speed, cmd);
        break;

    case ROBOT_ALIGN: {
        /* 根据 cx 偏差计算横移方向 + 同时前进 */
        int16_t center = IMG_WIDTH / 2;
        int16_t error  = (int16_t)ctrl->ball.cx - center;

        int16_t vy = 0;
        if (error > (int16_t)ctrl->config.align_threshold) {
            vy =  ctrl->config.align_speed;   /* 球偏右 -> 右移 */
        } else if (error < -(int16_t)ctrl->config.align_threshold) {
            vy = -ctrl->config.align_speed;   /* 球偏左 -> 左移 */
        }
        /* cx 在阈值内时 vy=0, 仅前进 */
        mecanum_calc(ctrl->config.approach_speed, vy, 0, cmd);
        break;
    }

    case ROBOT_APPROACH:
        /* 直行前进 */
        mecanum_calc(ctrl->config.approach_speed, 0, 0, cmd);
        break;

    case ROBOT_COLLECT:
        /* 减速前进 + 启动收集 */
        mecanum_calc(ctrl->config.approach_speed / 2, 0, 0, cmd);
        cmd->collector_on = true;
        break;

    case ROBOT_COMM_LOST:
    case ROBOT_OBSTACLE:
        /* 四轮全部停车 */
        break;
    }
}

const char* Robot_StateName(RobotState_t state)
{
    switch (state) {
        case ROBOT_SEARCH:    return "SEARCH";
        case ROBOT_ALIGN:     return "ALIGN";
        case ROBOT_APPROACH:  return "APPROACH";
        case ROBOT_COLLECT:   return "COLLECT";
        case ROBOT_COMM_LOST: return "COMM_LOST";
        case ROBOT_OBSTACLE:  return "OBSTACLE";
        default:              return "UNKNOWN";
    }
}
