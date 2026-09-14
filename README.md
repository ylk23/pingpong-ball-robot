# Pingpong Ball Robot 🏓🤖

基于 **OpenMV** + **STM32** + **麦克纳姆轮** 的乒乓球捡拾小车。

## 项目结构

```
pingpong-ball-robot/
├── openmv/                   ← 视觉模块（已完工 ✅）
│   ├── main.py               #   入口：初始化摄像头+UART，主循环检测发送
│   ├── ball_detector.py      #   乒乓球检测器：颜色阈值 + 圆度筛选
│   └── vision_config.py      #   视觉参数配置（阈值/面积/圆度）
├── stm32/                    ← 主控模块（逻辑已完工 ✅，HAL待填充 ⏳）
│   ├── Core/
│   │   ├── Inc/
│   │   │   ├── main.h              # 主程序配置（引脚定义/HAL句柄）
│   │   │   ├── uart_protocol.h     # $BALL 文本协议解析器
│   │   │   ├── robot_control.h     # 麦克纳姆轮状态机
│   │   │   └── motor_control.h     # 四轮独立电机抽象接口
│   │   └── Src/
│   │       ├── main.c              # 主循环（HAL集成框架）
│   │       ├── uart_protocol.c     # 协议解析实现
│   │       ├── robot_control.c     # 麦轮运动学 + 6种状态决策
│   │       └── motor_control.c     # 电机驱动（PWM/GPIO待填充）
├── protocol/                 ← 通信协议定义
│   └── uart_protocol.md      # UART 协议文档 (115200 8N1)
├── docs/                     ← 硬件文档
│   ├── hardware_connections.md    # 接线参考
│   └── hardware_pin_template.md   # 引脚配置模板（待填）
├── .gitignore
└── README.md
```

## 技术栈

| 模块 | 技术 | 状态 |
|------|------|------|
| 视觉识别 | OpenMV + MicroPython | ✅ 代码已完成，需校准颜色阈值 |
| 通信协议 | UART 115200 8N1, `$BALL` 文本协议 | ✅ 已定稿 |
| 运动控制 | 麦克纳姆轮四轮独立控制 | ✅ 运动学已完成 |
| 决策逻辑 | 有限状态机 (SEARCH/ALIGN/APPROACH/COLLECT/COMM_LOST/OBSTACLE) | ✅ 已完成 |
| STM32 底层 | HAL 库 (PWM/GPIO/UART) | ⏳ 需 CubeMX 生成后填充 |
| 收集机构 | GPIO 控制 | ✅ 接口已预留 |

## 快速开始

### 1. 视觉调试
1. 安装 [OpenMV IDE](https://openmv.io/pages/download)（已装于 `D:\OpenMV`）
2. 打开 `openmv/main.py`，连接 OpenMV 摄像头
3. 运行「工具 → 机器视觉 → 阈值编辑器」校准橙色阈值
4. 更新 `openmv/vision_config.py` 中的 `ball_color_threshold`

### 2. STM32 开发
1. 下载 [STM32CubeMX](https://www.st.com/en/development-tools/stm32cubemx.html)
2. 根据实际型号新建工程，配置引脚
3. 将 `stm32/Core/` 下的 .h/.c 文件复制到生成工程中
4. 在 CubeMX 生成的 `main.c` 中集成主循环调用

## 通信协议

波特率 `115200` · 8N1 · 周期 `100ms` · 超时 `300ms`

```
检测到球: $BALL,1,cx,cy,area
无球:     $BALL,0,0,0,0
```

## 协作说明

本项目为两人协作开发，请遵守 Git 工作流：

1. 每次工作前先 `git pull`
2. 从 `main` 创建功能分支
3. 完成功能测试通过后合并回 `main`
4. 不要直接修改 `main`
