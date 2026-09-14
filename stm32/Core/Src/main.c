/**
 * @file    main.c
 * @brief   主程序 — 集成 UART 接收、状态机决策、电机控制
 *
 * 使用方式:
 *   1. STM32CubeMX 生成工程后, 将此文件替换生成的 main.c
 *   2. 根据实际引脚配置更新 main.h
 *   3. 在 stm32f1xx_it.c 的 USARTx_IRQHandler 中调用 UART_OnByteReceived()
 *
 * 注意:
 *   - 此文件使用 HAL 库, 与 CubeMX 生成的初始化兼容
 *   - MX_xxx_Init() 函数由 CubeMX 自动生成, 不要手动修改
 */

#include "main.h"
#include "uart_protocol.h"
#include "robot_control.h"
#include "motor_control.h"

/* ========== 全局变量 ========== */
static UartParser_t      uart_parser;
static RobotController_t robot_ctrl;
static MotorCommand_t    motor_cmd;

static BallData_t        ball_data;

/* HAL 句柄（由 CubeMX 生成的外部变量） */
extern UART_HandleTypeDef UART_HANDLE;

/* ========== 串口单字节中断接收 ========== */
void UART_OnByteReceived(uint8_t byte)
{
    uint32_t tick = HAL_GetTick();

    /* 喂给协议解析器 */
    if (UART_Protocol_Feed(&uart_parser, (char)byte, tick)) {
        /* 一条完整消息解析完毕, 提取数据 */
        if (UART_Protocol_GetResult(&uart_parser, &ball_data)) {
            Robot_SetBallData(&robot_ctrl, &ball_data);
        }
    }
}

/* ========== 障碍物检测 ========== */
static bool ReadObstacleSensor(void)
{
    /* TODO: 根据实际传感器类型实现
     *   红外/超声波: 返回 true = 有障碍物
     *   此处默认返回 false */
    return false;
}

/* ========== 主循环 ========== */
static void MainLoop(void)
{
    uint32_t tick = HAL_GetTick();

    /* 1. 读取传感器 */
    bool obstacle = ReadObstacleSensor();

    /* 2. 更新状态机 */
    Robot_Update(&robot_ctrl, tick, obstacle);

    /* 3. 获取运动指令 */
    Robot_GetCommand(&robot_ctrl, &motor_cmd);

    /* 4. 执行电机控制 */
    Motor_ApplyCommand(&motor_cmd);
}

/* ========== 系统初始化（CubeMX 生成，此处仅声明） ========== */
extern void SystemClock_Config(void);
extern void MX_GPIO_Init(void);
extern void MX_DMA_Init(void);
extern void MX_USART1_UART_Init(void);
extern void MX_TIMx_Init(void);     /* TODO: 替换为实际 TIM 初始化函数名 */

/* ========== 主函数 ========== */
int main(void)
{
    /* HAL 库初始化 */
    HAL_Init();

    /* 配置系统时钟 */
    SystemClock_Config();

    /* 初始化外设（由 CubeMX 生成） */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_USART1_UART_Init();
    MX_TIMx_Init();

    /* 初始化应用层模块 */
    UART_Protocol_Init(&uart_parser);
    Robot_Init(&robot_ctrl, NULL);      /* 使用默认参数 */
    Motor_Init();

    /* 启动 UART 中断接收（单字节） */
    HAL_UART_Receive_IT(&UART_HANDLE, (uint8_t *)UART_RX_BUF_SIZE, 1);

    /* 启动电机 PWM */
    /* TODO: HAL_TIM_PWM_Start(&htimx, TIM_CHANNEL_x); 每个通道 */

    /* 主循环 */
    while (1)
    {
        MainLoop();
        HAL_Delay(MAIN_LOOP_DELAY_MS);
    }
}

/* ========== HAL 中断回调 ========== */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART_HANDLE.Instance) {
        /* TODO: 读取收到的字节并传给 UART_OnByteReceived()
         *   此处需根据实际 DMA/IT 配置实现
         *   简单 IT 模式: 在 USARTx_IRQHandler 中直接调用 */
    }
}

/* ========== 错误处理 ========== */
void Error_Handler(void)
{
    __disable_irq();
    /* 用户可在此添加错误指示（如 LED 闪烁） */
    while (1) {}
}
