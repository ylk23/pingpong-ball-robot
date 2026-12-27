# 捡球机器人联调交接手册

本分支使用 OpenMV H7 Plus 识别乒乓球，KPZ32 STM32F103C8T6 负责选球、对准、四轮运动、IMU 航向定位、红外计球、叶轮吸球与升降机自动卸球。**当前整车全模块闭环已实车跑通！推荐直接烧录 [`bt_pickup_home_v9_10balls.hex`](firmware/bt_pickup_home_v9_10balls.hex)，详细说明见 [`stm32_bt_pickup_home/README.md`](stm32_bt_pickup_home/README.md)。**

## 1. 首次接车与最新固件

1. 备份板上文件。将 [openmv_v2](openmv_v2) 里的 `detector.py`、`communication.py`、`vision_config.py`、`ball_fomo.tflite` 放在相机 `/flash` 根目录，启动脚本使用 [openmv_led/main.py](openmv_led/main.py)。只保留一个 `main.py`。请勿混用仓库根目录的旧版 `openmv/main.py`。
2. 在 IDE 确认 `FOMO loaded` 为 `True`。蓝闪表示无球，绿闪表示单球偏差不超过 `30 px`，黄闪表示单球偏离，青闪表示多球。红色提示初始化或视觉异常，紫色提示串口初始化或发送异常。
3. **STM32 整车终版固件首选 [`bt_pickup_home_v9_10balls.hex`](firmware/bt_pickup_home_v9_10balls.hex)**（单模块分步测试仍可使用 `continuous_test.hex` / `vision_rx.hex`）。预编译文件校验见 [SHA256SUMS](firmware/SHA256SUMS)。
4. 沿用实车供电方式，**主板 `11.1V` 电池供电和电脑 USB 供电严禁同时开启**。独立供电模块共地，两板 `5V` 输出不并接；升降驱动板 `5V` 端子为输出端不接主板。
5. **蓝牙与多轮自动闭环（`bt_pickup_home_v9_10balls.hex`）**：
   - **方向键（`▲ ▼ ◄ ►` / 左移 / 右移）**：恢复原车按住移动、松手即停；自动运行中途按方向键立即打断自动任务切回手动遥控。
   - **按钮 1（`$XJBZ!`）**：**以当前位置和朝向自动标定新回家起点 `(0, 0, 0°)`** 并启动多轮自动捡球（`20%` 占空比叶轮全程常转，每轮先直行 `400 mm` → 梯形中线对准追球 → 无球 `0.5 s` 进入 `360°` 自转搜球）。
   - **双条件自动回家卸球（回家全程锁死关闭视觉与叶轮）**：① 红外计满 **`10` 球** 返航回 `(0, 0, 0°)` → 自动升降卸球（升 `22s` → 顶停 `10s` → 降 `27s`）→ 等完全降到底自动清零本轮计数并重新出发下一轮；② `360°` 自转一周无球返航回 `(0, 0, 0°)` → 若有余球（`1~9` 球）自动升降卸完降到底 → 彻底停机。
   - **按钮 2（`$ZYBZ!`）/ 停止键（`$TZ!`）**：全车立即急停。
   - **按钮 3（`$HOME!` / `$BTN3!`）**：原地停下 → 自动回家回正朝向 → 彻底停机。
   - **按钮 4（`$LIFT!` / `$BTN4!`）**：一键自动升降卸球（上升 `22s` → 顶停 `10s` → 下降 `27s`）。

## 2. 接线（整车全模块终版，零引脚冲突）

| 接口 | 主板引脚与丝印位置 | 外设与注意事项 |
|---|---|---|
| 视觉 | `PB11` (`USART3_RX`，左上【用户接口】) | OpenMV `P4 TX`，共地，`P5` 不接 |
| 四轮总线 | `PB10` (`USART3_TX`) | 仅主板发运动指令（`#007/#009/#006/#008`，脉宽 `0600..2400`） |
| 蓝牙模块 | `PB6 TX / PB7 RX` (`USART1` 重映射，顶排【PWM 舵机口 `3 / 4`】白针) | 口 `3` 白针→蓝牙 `RXD`，口 `4` 白针→蓝牙 `TXD`（跳线帽在 `5V` 档，`115200 8N1`） |
| IMU | `PA2 TX / PA3 RX` (`USART2`，底排【传感器 `S3-SSA3 / S4-SSA4`】) | `PA2→IMU RX`，`PA3(IPU)←IMU TX`，共地，`20 Hz` 欧拉角 |
| 左前 / 右前编码器 | `PA0/PA1` (`TIM2`, `S1`)，`PA6/PA7` (`TIM3`, `S5-SSD5/S6-SSD6`) | 方向修正 `-1 / +1`，`4000 CPR` |
| 吸球叶轮 MOS | `PB0`（底排【传感器 `S3`】紧挨 IMU 线那针 `SSD3`，镜像 `PB3/PB9`） | `1 ms` `SysTick` PWM，默认 `20%` 占空比 |
| 升降机继电器 | `PA5` (`S6-SSA6` = 上升 `IN1`)，`PA4` (`S5-SSA5` = 下降 `IN2`) | `0 Ω` 直连输出，软硬件互锁 + `50 ms` 死区；驱动板 `5V` 悬空 |
| 红外对射计球 | `PB1`（【传感器 `S4`】紧挨 IMU 线那针 `SSD4`）**或** `PB4`（【PWM 舵机口 `5`】白针） | 双通道同时监听，自适应高低有效电平，`>=4 ms` 遮挡即计 |
| 启停 / 工作灯 / 蜂鸣器 | `PA8` (`KEY1`) / `PB13` (`NLED`) / `PB5` (`BEEP`) | 蜂鸣器支持 `1~5` 声现场状态提示；内置 `0x0800F800` 掉电黑匣子日志 |
| USB 调试镜像 | `PA9` (`USART1_TX`) | `115200 8N1` 与蓝牙同步输出日志（严禁与 `11.1V` 电池同时通电） |

所有串口均为 `115200 8N1`。接线调整前断电。

## 3. 源码和固件对照

| 工程 | 固件 | 用途 |
|---|---|---|
| **[stm32_bt_pickup_home](stm32_bt_pickup_home)** | **[bt_pickup_home_v9_10balls](firmware/bt_pickup_home_v9_10balls.hex)** | **整车全模块闭环终版（蓝牙遥控+视觉捡球+计满10球/无球360°返航+自动升降卸球+黑匣子）** |
| [stm32_continuous](stm32_continuous) | [continuous_test](firmware/continuous_test.hex) | 早期连续捡球分步基线 |
| [stm32_reacquire](stm32_reacquire) | [reacquire_test](firmware/reacquire_test.hex) | 单球稳定版，支持转向后重新获取 |
| [stm32_search_led](stm32_search_led) | [search_led_test](firmware/search_led_test.hex) | 当前诊断入口，搜索未通过 |
| [stm32_search](stm32_search) | [search_test](firmware/search_test.hex) | IMU 搜索实验，无诊断灯 |
| [imu_bench](imu_bench) | [KPZ32_IMU_PA23_USB](firmware/KPZ32_IMU_PA23_USB.hex) | 独立串口诊断，不发电机指令 |
| [stm32_vision](stm32_vision) | [vision_rx](firmware/vision_rx.hex) | 仅接收打印 |
| [stm32_target](stm32_target) | [target_static](firmware/target_static.hex) | 静止选球锁定 |
| [stm32_align](stm32_align) | [align_test](firmware/align_test.hex) | 仅原地对准 |
| [stm32_approach](stm32_approach) | [approach_test](firmware/approach_test.hex) | 接近后停车，未执行末段 |
| [stm32_final_run](stm32_final_run) | [final_run_test](firmware/final_run_test.hex) | 早期单球末段定距实验 |

## 4. 编译与回归

完整克隆本分支。Windows PowerShell 需要 Git、Arm GNU 工具链和本机 GCC 在 PATH。以仓库根目录为起点执行以下命令。

```powershell
git switch integration/vision-pickup-imu
cd integration/stm32_continuous
.\test.ps1
.\build.ps1
```

生成的 HEX 和 ELF 位于当前工程目录，不会覆盖 firmware 归档。九个 stm32_* 工程直接使用仓库内 stm32_firmware_project 的 CMSIS、标准外设库和链接脚本。不要单独复制子目录。stm32_vision 无独立 test.ps1，解析器测试包含在 stm32_target 中。imu_bench 为历史入口和专用串口源码归档，旧构建依赖另一个厂商工程的预编译对象，未包含在九个构建目标中，优先使用配套 HEX。

各阶段保留独立快照，修改实验版不会同步到稳定版。接收器和目标管理器由多个工程共享，修改前请回归连续版与搜索版。搜索版 mock_imu.c 仅用于电脑测试。

## 5. 参数和通信

- QVGA 320×240，原点左上。初选 cy 最大，按颜色与 30 px 邻域跟踪。水平偏差 cx−160，右侧为正。旋转幅值 100，±15 px 对准，直行超过 ±30 px 停车重对准。左转指令按 LF/RF/LR/RR 为 -100/+100/-100/+100。总线编号 007/009/006/008，右后极性反转。
- 直行参考 150，实车四轮 99/150/100/150。轮径 80 mm，每圈 4000 计数，双轮平均，每 20 ms 采样。任一轮 300 ms 无计数触发保护。单球 2000 mm、30 秒上限，单次对准 6 秒。
- [距离模型](stm32_continuous/range.c) 以镜头地面投影为参考，高 500 mm，球半径 20 mm，焦距 295 px，中心行 120，俯角正切 0.3612055。视觉估距 ≤700 mm 交接，编码器再走固定 1100 mm。此值来自实车试验，旧接近版曾实测约 1100 mm 停车，原因未确认。近球可能越过，前段超过 900 mm 时总行程保护可能提前触发。末段空帧继续走，通信异常仍退出。
- [发送端](openmv_v2/communication.py) → [接收端](stm32_vision/vision_rx.c)。小端二进制，AA 55、LEN、seq(uint16)、status、N、N 组 cx(uint16)/cy(uint16)/color(uint8)、CRC16/MODBUS。LEN=4+5N，最多 10 球。CRC 从 LEN 到最后一个数据字节。颜色 0 未知、1 白、2 橙。状态 01 正常（N=0 为空场）、03 截断、04 采集异常、08 处理异常。目标周期 50 ms，200 ms 无新帧失效。序号属于整帧，列表下标不能作跨帧 ID。

## 6. 已解决的关键联调归档记录（2026-12-26）

1. **IMU 通信恢复与航向标定**：`PA3` 配置为内部上拉（`GPIO_Mode_IPU`）并确认 IMU 正常工作模式后，`20 Hz` 欧拉角稳定零错包；针对 `720°` 单向左转欠量测完成 `POSE_YAW_SCALE = 1.019` 标定 + 返航反向解旋归零 + 原地自转轮胎横滑位移剔除 + 提前 `3.2°` 导前刹车与停稳 `0.38s` 二次微调。
2. **总线电机合法脉宽与配重破静摩擦**：众灵总线电机 `#006..#009` 仅接受 `P0600..P2400`（`1500 ± 900`），直行采用稳健档 `v = 450`；针对车尾 `2 kg` 配重块负载采用 `148` 起步破静摩擦（`0.18s`）→ `132` 慢速搜球 + IMU 闭环防卡死阶梯补力。
3. **升降机与叶轮驱动引脚迁移**：避开底板 `DJ0..DJ5` 串联 `1 kΩ` 排阻 `rpp1/rpp2` 压降，升降机接 `PA5`（`S6-SSA6` 上升）/ `PA4`（`S5-SSA5` 下降）`0 Ω` 直驱；叶轮接 `PB0`（`S3-SSD3`）由 `1 ms` `SysTick` 中断输出精准 `20%` PWM。
4. **双接口红外计数与掉电黑匣子**：`1 kHz` 数字滤波同时监听 `PB1 (S4-SSD4)` 与 `PB4 (DJ5)`，计满 `10` 球立即锁死返航卸球；片内 Flash `0x0800F800` 保存最近一轮完整状态事件，关电池再插 USB 仍可回放。
