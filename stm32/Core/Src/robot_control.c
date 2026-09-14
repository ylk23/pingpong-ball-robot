#include "robot_control.h"

/* 默认控制参数 */
static const RobotConfig_t DEFAULT_CONFIG = {
    .align_threshold   = 20,       /* cx 偏差 < 20 认为已居中 */
    .area_approach     = 2000,     /* 面积 > 2000 认为足够近 */
    .search_speed      = 200,      /* 搜索旋转速度 */
    .align_speed       = 300,      /* 对准转向速度 */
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
        /* 有球 -> 开始对准 */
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
        /* 收到有效数据后自动恢复 */
        if (ctrl->ball.valid) {
            if (ctrl->ball.status == 1)
                change_state(ctrl, ROBOT_ALIGN, tick_ms);
            else
                change_state(ctrl, ROBOT_SEARCH, tick_ms);
        }
        break;

    case ROBOT_OBSTACLE:
        /* 障碍物消失后回到搜索 */
        change_state(ctrl, ROBOT_SEARCH, tick_ms);
        break;
    }
}

void Robot_GetCommand(const RobotController_t *ctrl, MotorCommand_t *cmd)
{
    cmd->left_speed  = 0;
    cmd->right_speed = 0;
    cmd->collector_on = false;

    switch (ctrl->state)
    {
    case ROBOT_SEARCH:
        /* 原地旋转搜索 */
        cmd->left_speed  =  ctrl->config.search_speed;
        cmd->right_speed = -ctrl->config.search_speed;
        break;

    case ROBOT_ALIGN: {
        /* 根据 cx 偏差计算转向 */
        int16_t center = IMG_WIDTH / 2;         /* 160 */
        int16_t error  = (int16_t)ctrl->ball.cx - center;

        if (error > (int16_t)ctrl->config.align_threshold) {
            /* 球偏右 -> 右转 */
            cmd->left_speed  =  ctrl->config.align_speed;
            cmd->right_speed = -ctrl->config.align_speed;
        } else if (error < -(int16_t)ctrl->config.align_threshold) {
            /* 球偏左 -> 左转 */
            cmd->left_speed  = -ctrl->config.align_speed;
            cmd->right_speed =  ctrl->config.align_speed;
        } else {
            /* 已居中 -> 前进 */
            cmd->left_speed  = ctrl->config.approach_speed;
            cmd->right_speed = ctrl->config.approach_speed;
        }
        break;
    }

    case ROBOT_APPROACH:
        cmd->left_speed  = ctrl->config.approach_speed;
        cmd->right_speed = ctrl->config.approach_speed;
        break;

    case ROBOT_COLLECT:
        cmd->left_speed  = ctrl->config.approach_speed / 2;
        cmd->right_speed = ctrl->config.approach_speed / 2;
        cmd->collector_on = true;
        break;

    case ROBOT_COMM_LOST:
    case ROBOT_OBSTACLE:
        /* 停车 */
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
