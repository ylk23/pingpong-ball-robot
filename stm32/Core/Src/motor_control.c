#include "motor_control.h"

/* ============================================================
 * 麦克纳姆轮电机控制实现
 *
 * 待办: CubeMX 生成代码后，在此文件补充具体的 HAL 调用：
 *   - TIM 输出 4 路 PWM（对应 FL/FR/RL/RR）
 *   - GPIO 控制每个电机的方向（H 桥）
 *   - GPIO 控制收集机构舵机/电机
 * ============================================================ */

void Motor_Init(void)
{
    /* TODO: 初始化 4 路 PWM 定时器、方向引脚、收集机构引脚 */
}

static int16_t clamp(int16_t val, int16_t min, int16_t max)
{
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

void Motor_SetSpeed(int16_t fl, int16_t fr, int16_t rl, int16_t rr)
{
    fl = clamp(fl, -1000, 1000);
    fr = clamp(fr, -1000, 1000);
    rl = clamp(rl, -1000, 1000);
    rr = clamp(rr, -1000, 1000);

    /* TODO: 根据正负设置各电机方向 GPIO，根据绝对值设置 PWM 占空比 */
    (void)fl; (void)fr; (void)rl; (void)rr;
}

void Motor_SetCollector(bool on)
{
    /* TODO: 控制收集机构启停 */
    (void)on;
}

void Motor_Stop(void)
{
    Motor_SetSpeed(0, 0, 0, 0);
}

void Motor_ApplyCommand(const MotorCommand_t *cmd)
{
    if (cmd == NULL) {
        Motor_Stop();
        return;
    }
    Motor_SetSpeed(cmd->fl_speed, cmd->fr_speed, cmd->rl_speed, cmd->rr_speed);
    Motor_SetCollector(cmd->collector_on);
}
