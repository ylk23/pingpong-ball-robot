#include "motor_control.h"

/* ============================================================
 * 电机控制实现
 *
 * 待办: CubeMX 生成代码后，在此文件补充具体的 HAL 调用：
 *   - TIM 输出 PWM 控制电机转速
 *   - GPIO 控制电机方向（H 桥）
 *   - GPIO 控制收集机构舵机/电机
 * ============================================================ */

void Motor_Init(void)
{
    /* TODO: 初始化 PWM 定时器、方向引脚、收集机构引脚 */
}

static int16_t clamp(int16_t val, int16_t min, int16_t max)
{
    if (val < min) return min;
    if (val > max) return max;
    return val;
}

void Motor_SetSpeed(int16_t left_speed, int16_t right_speed)
{
    /* 限幅 */
    left_speed  = clamp(left_speed,  -1000, 1000);
    right_speed = clamp(right_speed, -1000, 1000);

    /* TODO: 根据正负设置方向 GPIO，根据绝对值设置 PWM 占空比 */
    (void)left_speed;
    (void)right_speed;
}

void Motor_SetCollector(bool on)
{
    /* TODO: 控制收集机构启停 */
    (void)on;
}

void Motor_Stop(void)
{
    Motor_SetSpeed(0, 0);
    /* TODO: 也可直接拉低所有 PWM 输出和使能引脚 */
}

void Motor_ApplyCommand(const MotorCommand_t *cmd)
{
    if (cmd == NULL) {
        Motor_Stop();
        return;
    }
    Motor_SetSpeed(cmd->left_speed, cmd->right_speed);
    Motor_SetCollector(cmd->collector_on);
}
