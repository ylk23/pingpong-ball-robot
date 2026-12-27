> **【2026-12-27 最新整车全闭环状态】请优先阅读 [整车联调交接手册](integration/README.md) 与 [整车闭环固件说明](integration/stm32_bt_pickup_home/README.md)**。  
> 实车已全面打通：**手机蓝牙原车方向遥控 + 按钮 1 原地标定起点出发 + OpenMV FOMO v5 视觉追球（`20%` 常转叶轮）+ 红外计满 `10` 球 / 无球 `360°` IMU 自转双条件自动返航 + 回起点自动升降机卸球循环（升 `22s`→顶停 `10s`→降 `27s`）+ 按钮 3 一键回家 + 按钮 4 一键自动升降 + 片内 Flash 掉电黑匣子日志**。  
> - **最新实车终版 STM32 固件**：[`firmware/bt_pickup_home_v9_10balls.hex`](firmware/bt_pickup_home_v9_10balls.hex)（配套 OpenMV 使用 [`integration/openmv_v2/`](integration/openmv_v2) + [`integration/openmv_led/main.py`](integration/openmv_led/main.py)）。下面同时保留早期单板视觉直驱版归档说明。

# Pingpong Ball Robot — OpenMV Cam H7 Plus + STM32F103C8T6 视觉捡球小车

> **给全新 AI Agent / 队友的完整接手手册（Single Source of Truth）**  
> 本仓库自包含当前**实车已部署并验证通过**的全部资源：**OpenMV 端代码与 FOMO v5 模型**、**可直接烧录的 STM32 最新 `.hex` 固件**、**可直接编译的完整 STM32 工程**、**153 张纯球馆已标注训练集与训练脚本**、以及 **PC 端离线校验与部署工具**。队友或全新 AI Agent 仅凭本仓库即可完成 OpenMV 调参、STM32 改代码重编译、FOMO 增量补训与离线回归校验。

---

## 0. 硬件安全红线（AI Agent 必读，违反会烧主板！）

1. **严禁在插着 STM32 主板 USB（`COM8`）时打开 11.1V 电池总开关！**  
   - 原因：同时接入电脑 USB 5V 与 11.1V 电池供电会导致 5V 电源轨倒灌，历史已发生一次烧毁主板事故。
   - **安全操作规范**：
     - **烧录 STM32 固件时**：**关闭 11.1V 电池**，仅用 USB 连接电脑和主板 `COM8`。
     - **下地实测 / 联调时**：**拔掉主板 USB**，仅由 11.1V 电池给主板供电；OpenMV 的 5V 电源线已拔除，平时由**充电宝插 OpenMV USB**（或仅连电脑 `COM7` 调试，不接主板 5V）独立供电，OpenMV 与主板之间仅保留 **TX / RX / GND** 三线通信。
2. **OpenMV 写入后必做新会话校验**：通过 IDE 或 Raw REPL 写 `/flash/` 后，重启并核对字节数、SHA256 与 `RAM_FREE`。
3. **单一真相原则**：OpenMV 逻辑在 `openmv/`；STM32 源码与编译工程在 `stm32_firmware_project/`；切勿混入手机拍摄或非目标场地照片进训练集。

---

## 1. 仓库结构（全自包含）

```text
pingpong-ball-robot/
├── README.md                                  # 本文件（AI Agent 接手完整技术手册）
├── openmv/                                    # OpenMV Cam H7 Plus 板端 /flash/ 全部运行文件
│   ├── main.py                                #   上电启动调度器（依据标志文件分流）
│   ├── pingpong_pid_drive.py                  #   核心视觉 FOMO v5 + 连续低速自转 + 捡球主循环
│   ├── vision_config.py                       #   相机/ROI/几何测距查表/LAB复核配置
│   ├── move_test.py                           #   独立直行/自转标定测试脚本
│   ├── ball_fomo.tflite                       #   纯球馆 INT8 FOMO v5 模型（部署为 /flash/ball_fomo.tflite）
│   └── ball_fomo_meta.json                    #   模型网格、类别与验证集指标元数据
├── firmware/                                  # STM32F103C8T6 最新实测固件（直接可烧录）
│   ├── bt_pickup_home_v9_10balls.hex          # ★最新整车闭环终版：蓝牙遥控+视觉捡球+计满10球/360°无球返航+自动升降卸球（84,007 B）
│   ├── car_vision_encoder_bt_pb67_20261225.hex # 旧版直驱基线：双前轮编码器 + USART1重映射PB6/PB7接蓝牙（72,884 B）
│   └── car_vision_encoder_20261221.hex        # 旧版USB基线：双前轮编码器 + 默认PA9/PA10 USB串口（72,847 B）
├── integration/                               # ★当前主推：OpenMV 二进制协议 + STM32 状态机全模块闭环工程
│   ├── README.md                              #   整车联调总交接手册与全模块接线表
│   ├── stm32_bt_pickup_home/                  #   ★最新全功能 STM32 源码、单元测试 (test.ps1) 与一键编译 (build.ps1)
│   ├── openmv_v2/ & openmv_led/               #   配套 OpenMV FOMO v5 二进制帧 (`AA 55 + CRC16`) 发送端
│   └── firmware/                              #   各里程碑预编译 `.hex` 与 `SHA256SUMS`
├── stm32_firmware_project/                    # 完整可编译 STM32 固件工程（GCC + Keil）
│   ├── build.ps1                              #   一键 arm-none-eabi-gcc 编译脚本（自动找工具链）
│   ├── USER/                                  #   核心业务源码（z_main.c, z_encoder.c, car_forward_calibration.c 等）
│   ├── src/                                   #   底层外设驱动（z_usart.c, z_timer.c, z_gpio.c, z_kinematics.c 等）
│   ├── GCC_BUILD/                             #   链接脚本 stm32f103c8.ld
│   ├── CMSIS/ & Libraries/                    #   STM32F10x 标准外设库与启动文件
│   └── Project/                               #   Keil MDK 工程文件
├── ml_fomo/                                   # PC 端 FOMO v5 训练、标注与原生空场采集工具
│   ├── collect_empty_spin.py                  #   5 轮慢速自转 360° 原生空场自动抓拍脚本
│   ├── train_fomo.py                          #   INT8 FOMO 训练与 TFLite 量化导出脚本
│   ├── label_balls.py / prelabel_balls.py     #   交互式球心标注与预标注工具
│   └── dataset_venue_153/                     #   153 张纯 OpenMV 球馆原生训练集（2.44 MB）
│       ├── labels.json                        #     已人工核验的 153 张图球心标注（白 426 / 橙 109 / 空场 42）
│       └── images/                            #     112 张球馆有球实拍 + 41 张去重原生空场图
└── tools_pc/                                  # PC 端离线回归自检与板端同步工具
    ├── preflight_offline.py                   #   离线预检总入口（408+ 项断言）
    ├── verify_*.py                            #   视觉/状态机/脉冲与连续自转/固件帧格式单元测试
    ├── omv_emu.py / driver_loader.py          #   OpenMV MicroPython 离线仿真加载器
    └── deploy_driver.py / restore_board.ps1   #   串口部署与板端恢复脚本
```

### 当前实车板端文件校验表（2026-12-21 已实机核对）

| 目标平台 | 文件路径 | 大小 (Bytes) | SHA256 (前 16 位) | 说明 |
|---|---|---:|---|---|
| OpenMV | `/flash/main.py` | 29,589 | `c5c3572a13517089` | 上电调度与安全停轮 |
| OpenMV | `/flash/pingpong_pid_drive.py` | 136,999 | `cdb68f45a7f1e274` | 当前实测主循环版本 |
| OpenMV | `/flash/vision_config.py` | 81,957 | `fe899d4dda63b3ff` | 相机/ROI/几何标定配置 |
| OpenMV | `/flash/move_test.py` | 11,847 | `72cab52783b8e8ab` | 独立运动标定脚本 |
| OpenMV | `/flash/ball_fomo.tflite` | 31,600 | `d46af0344f635aa7` | FOMO v5 纯球馆 INT8 模型 |
| OpenMV | `/flash/field.on` | 0 | — | **空标志文件**：存在时上电自动进入捡球主循环 |
| STM32 (★整车闭环终版) | `firmware/bt_pickup_home_v9_10balls.hex` | 84,007 | `a28ce372647cf631` | 蓝牙遥控 + FOMO 捡球 + 计满 10 球 / 360° 无球返航 + 自动升降卸球 + 黑匣子 |
| STM32 (旧直驱蓝牙版) | `firmware/car_vision_encoder_bt_pb67_20261225.hex` | 72,884 | `b8d1e48e12e4c360` | `USART1` 重映射到 `PB6/PB7`（PWM 舵机口 `3/4`）接蓝牙 |
| STM32 (USB基线版) | `firmware/car_vision_encoder_20261221.hex` | 72,847 | `7f089203acf2bc80` | 默认 `USART1=PA9/PA10`（USB），逐字节校验 PASS |

> **OpenMV `/flash/` 标志文件机制（`main.py`）**：
> - 存在 `/flash/field.on` 且不存在 `/flash/movetest.on` → 上电自动运行 `pingpong_pid_drive.py` 捡球主循环。
> - 存在 `/flash/movetest.on` → 运行 `move_test.py` 独立运动测试。
> - 调试完毕务必确认 `field.on` 在位且 `movetest.on` / `verbose.on` / `spin.cfg` 均已删除。

---

## 2. 系统架构、硬件接线与通信协议

### 2.1 硬件平台
- **视觉端**：OpenMV Cam H7 Plus（QVGA `320×240` RGB565，`RAM_FREE ≈ 4.10 MB`，单帧全流程 `129 ms / 7.7 fps`）。
- **主控端**：STM32F103C8T6（众灵 ZL-KPZ32 核心板 + ZL-KPZ-V3.4 底板），四轮独立电机（轮径 **`80 mm`**，周长 `251.327 mm`）。
- **编码器**：双前轮正交编码器（`CPR = 4000`，4 倍频，`GPIO_Mode_IN_FLOATING`）：
  - 左前轮 A/B 相：**`PA0 / PA1` → `TIM2`**，`sign_lf = -1`
  - 右前轮 A/B 相：**`PA6 / PA7` → `TIM3`**，`sign_rf = +1`
- **串口连接**：
  - **OpenMV**：`UART3`（`P4=TX, P5=RX`, `115200 8N1`） ↔ STM32 `USART3`（`PB10/PB11`，左上角【用户接口】）。**仅连 `TX / RX / GND`，禁止接 5V 互连线。**
  - **蓝牙模块（`16328A_5.0V`，最新固件默认启用 `USART1_REMAP_PB6_PB7=1`）**：接主板上方 PWM 舵机接口 **`3 / 4`**（`115200 8N1`，与 OpenMV 和 `PA2/PA3` 均完全独立，不影响按 `BOOT` 用 USB 烧录）：
    - 蓝牙 `RXD` → PWM 舵机口 **`3`** 白针（`PB6 / USART1_TX`）
    - 蓝牙 `TXD` → PWM 舵机口 **`4`** 白针（`PB7 / USART1_RX`，已配内部上拉 `IPU`）
    - 蓝牙 `GND` → 黑色 `GND` 针；蓝牙 `VDD` → `5V`（⚠️ **必须确认左下角【PWM 舵机电源切换】跳线帽在 `5V` 档，若在 `VIN` 档 11.1V 严禁直连蓝牙，需改档或从蓝牙/红外口取 `5V`**）。
    - 如需恢复默认 USB `PA9/PA10` 串口输出，将 `stm32_firmware_project/src/z_usart.h` 中 `USART1_REMAP_PB6_PB7` 改为 `0` 重编译即可。

### 2.2 通信协议（OpenMV ↔ STM32，115200 8N1）
1. **62 字节四轮直驱帧（当前主循环主要使用）**：
   - 格式：`{#006P<v0>T0000!#007P<v1>T0000!#008P<v2>T0000!#009P<v3>T0000!}`（62 字节）
   - 中位停轮为 `1500`：全停 `1500/1500/1500/1500`；直行四轮等速 `v = 900`；连续低速自转 `±150`（`1350 / 1650`）。
2. **编码器闭环与诊断指令（STM32 已内置，OpenMV 可一键开启）**：
   - `$FWD:<mm>[,<spd>]!`：闭环直行指定毫米数，到位回传 `$DONE:OK mm=... target=... lf=... rf=...!`
   - `$ENC?!` / `$ENCZ!` / `$ENCD!` / `$STOP!`：查里程 / 清零 / 底层寄存器诊断 / 急停。

---

## 3. 视觉算法（FOMO v5）与当前控制参数

### 3.1 FOMO v5 实测定量指标（v4 → v5，`@0.75, y>=73`）
- **模型**：轻量 INT8 FOMO（`120×160 → 15×20×3`，`background / white / orange`，`31,600 B`）。
- **55 帧原生空场误报**：**`18 → 2 (-88.9%)`**（橙球 `6 → 0`，白球 `12 → 2`，误报帧 `13/55 → 2/55`）。
- **112 帧球馆有球实拍**：精确率 **`94.7% → 98.6%`**（FP `23 → 6`），召回率 **`76.4% → 78.9%`**。
- **验证集 INT8**：白球 Precision `96.2%`（`@0.85` 达 `98.1%`），橙球 Precision **`100.0%`** / F1 `97.1%`，均值 F1 `0.9003`。
- **板端帧率**：**`5.2 → 7.7 fps (+48%)`**（`129 ms/帧`）。

### 3.2 当前 `openmv/pingpong_pid_drive.py` 关键参数

| 参数名 | 当前值 | 含义 |
|---|---|---|
| `USE_ENCODER_FWD` | `False` | 视觉追球 + 丢球直行余量模式（改 `True` 可启用 `$FWD:<mm>!` 编码器定距，`ENC_HANDOFF_MM = 680.0`） |
| `STOP_AFTER_LOST_MS` | `2000` | 球进入车头盲区丢失后，继续直行 **2.0 秒** 确保吸入 |
| `TURN_DEADZONE_PX` | `64.0` | 中线直行死区 `|cx - 160| <= 64 px`（中间 40% 直走，之外转向对准） |
| `TURN_SETTLE_MS` / `SEARCH_SETTLE_MS` | `0` / `0` | 连续低速自转（`±150`，`1350/1650`），无停顿脉冲 |
| `FOMO_HYBRID_ORANGE` / `FOMO_HYBRID_MS_WHITE` | `False` / `False` | 关闭高噪 LAB 旁路，使用纯 FOMO + `16×16` 球心 LAB 复核与地面门控 |

---

## 4. 完整开发、编译、训练与校验 SOP（给队友 & AI Agent）

### 4.1 修改并重新编译 STM32 固件
- **方式 A（推荐，命令行一键编译，无需 Keil）**：
  1. 确保电脑已安装 `arm-none-eabi-gcc`（或已安装 OpenMV IDE，其自带 ARM GCC）。
  2. 在 `stm32_firmware_project/` 目录执行：
     ```powershell
     powershell -ExecutionPolicy Bypass -File .\build.ps1
     # 若工具链在自定义路径：
     powershell -ExecutionPolicy Bypass -File .\build.ps1 -ToolchainRoot "C:\path\to\arm-toolchain"
     ```
  3. 生成的新固件位于 `stm32_firmware_project/build/car_vision_encoder_bt_pb67_20261225.hex`。
- **方式 B（Keil MDK）**：打开 `stm32_firmware_project/Project/` 下工程文件，确保 `USER/z_encoder.c` 与 `USER/z_main.c` 参与编译。
- **烧录步骤**：**先关 11.1V 电池** → 仅插主板 USB `COM8` → 按住 `BOOT` 进 ISP → 用 FlyMcu / STM32CubeProgrammer 烧录 `.hex` → **拔掉主板 USB 后再开电池**。

### 4.2 修改 OpenMV 代码与更新板端
1. 仅用 USB 连接 OpenMV 与电脑（`COM7`），勿同时开启主板 USB + 11.1V 电池。
2. 编辑 `openmv/pingpong_pid_drive.py` 或 `openmv/vision_config.py`。
3. 通过 OpenMV IDE（或 `tools_pc/deploy_driver.py`）写入 `/flash/`，确认 `/flash/field.on` 存在且 `/flash/ball_fomo.tflite` 在位。
4. 重启 OpenMV，在串口输出中确认 `FOMO_OK=True`、`RAM_FREE > 3.5 MB`。

### 4.3 在现有 153 张球馆数据集上增量补训 FOMO
仓库已内置 `ml_fomo/dataset_venue_153/`（112 张球馆有球图 + 41 张去重原生空场图 + `labels.json`）：
1. **采集新场地空场负样本**：连接 OpenMV USB，在无球场地运行 `python ml_fomo/collect_empty_spin.py`，将新图并入 `ml_fomo/dataset_venue_153/images/` 并更新 `labels.json`（空列表 `[]`）。
2. **标注新有球样本**（如需）：运行 `python ml_fomo/label_balls.py` 标注白球/橙球中心点（**严禁混入手机拍摄图**）。
3. **重训并量化导出 INT8 模型**（Python + TensorFlow 环境）：
   ```powershell
   python ml_fomo/train_fomo.py --dataset ml_fomo/dataset_venue_153 --epochs 100 --steps-per-epoch 32 --obj-weight 10.0
   ```
4. 将生成的 `ball_fomo_int8.tflite` 重命名为 `ball_fomo.tflite` 覆盖写入 OpenMV `/flash/ball_fomo.tflite`。

### 4.4 使用 `tools_pc/` 离线单元测试
`tools_pc/` 包含基于 MicroPython 离线仿真器的校验套件（`preflight_offline.py`、`verify_pulse_turn.py`、`verify_firmware_blob_shape.py` 等）。修改 `openmv/pingpong_pid_drive.py` 后可在 PC 端先跑离线校验再上板，避免语法/协议帧格式回归错误。
