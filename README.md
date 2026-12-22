# Pingpong Ball Robot — OpenMV Cam H7 Plus + STM32F103C8T6 视觉捡球小车

> **给全新 AI Agent 的快速接手入口（Single Source of Truth）**  
> 本仓库包含当前**实车已部署并验证通过**的 OpenMV 端全套代码与 INT8 FOMO v5 视觉模型、STM32 主板最新 `.hex` 固件与对应 `USER/` 核心源码、以及 PC 端训练/自动采负脚本。**切勿参考旧版 `$BALL` 协议或 CubeMX 占位架构，一切以本文档及 `openmv/`、`firmware/`、`stm32_user_src/` 当前代码为准。**

---

## 0. 硬件安全红线（AI Agent 必读，违反会烧主板！）

1. **严禁在插着 STM32 主板 USB（`COM8`）时打开 11.1V 电池总开关！**  
   - 原因：同时接入电脑 USB 5V 与 11.1V 电池供电会导致 5V 电源轨倒灌，历史已发生一次烧毁主板事故。
   - **安全操作规范**：
     - 烧录 STM32 固件时：**关闭 11.1V 电池**，仅用 USB 连接电脑和主板 `COM8`。
     - 下地实测/联调时：**拔掉主板 USB**，仅由 11.1V 电池给主板供电；OpenMV 的 5V 电源线已拔除，平时由**充电宝插 OpenMV USB**（或仅连电脑 `COM7` 调试，不接主板 5V）独立供电，OpenMV 与主板之间仅保留 **TX / RX / GND** 三线通信。
2. **不要直接编辑 `/flash` 下的代码而不做校验**：OpenMV 通过 REPL 写文件后必须在新会话下核对字节数、SHA256 与 `RAM_FREE`。
3. **仅修改确认过的模块**：OpenMV 逻辑全在 `openmv/pingpong_pid_drive.py` 与 `openmv/vision_config.py`；STM32 电机/编码器逻辑在 `stm32_user_src/z_main.c` 与 `stm32_user_src/z_encoder.c`。

---

## 1. 仓库结构与当前板端部署清单（已实测对齐）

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
│   └── car_vision_encoder_20261221.hex        #   双前轮编码器 + 62B 舵机直驱固件（72,847 B）
├── stm32_user_src/                            # 对应上述 .hex 固件的 STM32 USER/ 核心源码
│   ├── z_main.c / z_main.h                    #   主循环、USART1/USART3 协议解析、62B 舵机直驱
│   ├── z_encoder.c / z_encoder.h              #   TIM2/TIM3 四倍频正交编码器与 $FWD 定距闭环
│   ├── car_forward_calibration.c / .h         #   底盘直行标定接口
│   └── z_delay.c, z_fan.c/.h, z_lift.c/.h, z_sensor.c/.h, z_ultrasonic.c/.h, stm32f10x_conf.h, stm32f10x_it.c/.h, tb_table.h
└── ml_fomo/                                   # PC 端视觉训练与原生空场自动采集脚本
    ├── collect_empty_spin.py                  #   5 轮慢速自转 360° 原生空场自动抓拍脚本
    ├── train_fomo.py                          #   INT8 FOMO 训练与 TFLite 量化导出脚本
    ├── label_balls.py                         #   交互式球心标注工具
    └── prelabel_balls.py                      #   辅助预标注脚本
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
| STM32 | `firmware/car_vision_encoder_20261221.hex` | 72,847 | `7f089203acf2bc80` | 逐字节刷写校验 25,868/25,868 B PASS |

> **OpenMV `/flash/` 标志文件机制（`main.py`）**：
> - 存在 `/flash/field.on` 且不存在 `/flash/movetest.on` → 上电自动运行 `pingpong_pid_drive.py` 捡球主循环。
> - 存在 `/flash/movetest.on` → 运行 `move_test.py` 独立运动测试。
> - 调试完毕务必确认 `field.on` 在位且 `movetest.on` / `verbose.on` / `spin.cfg` 均已删除。

---

## 2. 系统架构与硬件接线

### 2.1 硬件平台
- **视觉端**：OpenMV Cam H7 Plus（QVGA `320×240` RGB565，板端可用内存 `RAM_FREE ≈ 4.10 MB`，单帧全流程 `129 ms / 7.7 fps`）。
- **主控端**：STM32F103C8T6（众灵 ZL-KPZ32 核心板 + ZL-KPZ-V3.4 底板），四轮独立电机（轮径 **`80 mm`**，周长 `251.327 mm`）。
- **编码器**：双前轮正交编码器（`CPR = 4000`，4 倍频，`GPIO_Mode_IN_FLOATING`）：
  - 左前轮 A/B 相：**`PA0 / PA1` → `TIM2`**，`sign_lf = -1`
  - 右前轮 A/B 相：**`PA6 / PA7` → `TIM3`**，`sign_rf = +1`
- **串口连接**：
  - OpenMV `UART3`（`P4=TX, P5=RX`, `115200 8N1`） ↔ STM32 `USART3`（`PB10/PB11`，与 `USART1` 双向兼容协议）。
  - **注意**：仅连 `TX / RX / GND`，**不接 5V 互连线**。

### 2.2 通信协议（OpenMV ↔ STM32，115200 8N1）

STM32 `z_main.c` 同时支持 **62 字节舵机直驱帧** 与 **ASCII `$` 文本指令**（`USART1` 与 `USART3` 均可收发）：

1. **62 字节四轮直驱帧（当前主循环主要使用）**：
   - 格式：`{#006P<v0>T0000!#007P<v1>T0000!#008P<v2>T0000!#009P<v3>T0000!}`（共 62 字节）
   - 舵机/电机中位停轮为 `1500`：
     - **全停帧**：`{#006P1500T0000!#007P1500T0000!#008P1500T0000!#009P1500T0000!}`
     - **直行**：四轮等速 `v = 900`（左/右轮按安装方向映射到 `1500 ± 900`）
     - **连续低速自转**：速度 `±150`（对应 `1350 / 1650`），无停顿脉冲
2. **编码器闭环与诊断指令（STM32 已内置，OpenMV 端可一键切换开启）**：
   - `$FWD:<mm>[,<spd>]!`：闭环直行指定毫米数（两段减速 + 双轮航向保持 + 堵转/超时保护），到位回传 `$DONE:OK mm=... target=... lf=... rf=...!`
   - `$ENC?!`：查询当前编码器计数与里程（返回 `$ENC lf=... rf=... mm=... cpr=4000 sign=-1,1 active=... !`）
   - `$ENCZ!`：编码器计数清零
   - `$ENCD!`：底层寄存器诊断（TIM2/TIM3 状态）
   - `$STOP!`：立即急停所有电机

---

## 3. 视觉算法（FOMO v5）与当前控制参数

### 3.1 FOMO v5 视觉升级要点
- **模型架构**：轻量 INT8 FOMO（`120×160 → 15×20×3`，类别：`background / white / orange`，`31,600 B`），直接运行于 OpenMV H7 Plus。
- **纯球馆数据集（153 张）**：彻底剔除 135 张宿舍图与 260 张手机视频帧；通过 `ml_fomo/collect_empty_spin.py` 在真实球馆 5 轮慢速 `±150` 自转抓取 55 张原生空场图（去重保留 41 张），与 112 张球馆有球实拍（白球 426 / 橙球 109）构成纯 OpenMV 球馆训练集（122 训练 / 31 验证）。
- **防误报加固**：
  - 训练端禁止对空场负样本做随机 copy-paste 贴球，`--epochs 100 --steps-per-epoch 32 --obj-weight 10.0`；
  - 推理端关闭两条高噪传统 LAB 旁路（`FOMO_HYBRID_ORANGE = False`、`FOMO_HYBRID_MS_WHITE = False`）；
  - 新增实测标定的球心 `16×16` LAB 亮度/色度复核 `fomo_ball_color_ok()` 与地面均匀度门控 `floor_ctx_ok()`。
- **实测定量指标（v4 → v5，`@0.75, y>=73`）**：
  - 55 帧原生空场误报：**`18 → 2 (-88.9%)`**（橙球 `6 → 0`，白球 `12 → 2`，误报帧 `13/55 → 2/55`）；
  - 112 帧球馆有球精确率：**`94.7% → 98.6%`**（FP `23 → 6`），召回率：**`76.4% → 78.9%`**；
  - 验证集 INT8：白球 Precision `96.2%`（`@0.85` 达 `98.1%`），橙球 Precision **`100.0%`** / F1 `97.1%`，均值 F1 `0.9003`；
  - 板端实时性：**`5.2 → 7.7 fps (+48%)`**（`129 ms/帧`）。

### 3.2 当前 `pingpong_pid_drive.py` 关键运行参数

| 参数名 | 当前值 | 含义与设计原因 |
|---|---|---|
| `USE_ENCODER_FWD` | `False` | 当前采用视觉追球 + 丢球直行余量模式（改 `True` 即可启用 `$FWD:<mm>!` 编码器定距交接，`ENC_HANDOFF_MM = 680.0`） |
| `STOP_AFTER_LOST_MS` | `2000` | 球进入车头盲区丢失后，继续直行 **2.0 秒** 确保球被吸入收集机构 |
| `TURN_DEADZONE_PX` | `64.0` | 中线直行死区 `|cx - 160| <= 64 px`（画面中间 40% 直接直走，之外则转向对准） |
| `TURN_SETTLE_MS` / `SEARCH_SETTLE_MS` | `0` / `0` | **连续低速自转**（速度 `±150`，`1350/1650`），无脉冲停顿 |
| `FOMO_HYBRID_ORANGE` / `FOMO_HYBRID_MS_WHITE` | `False` / `False` | 禁用传统 LAB 噪声旁路，纯 FOMO + 球心 LAB 复核 |

### 3.3 OpenMV LED 状态灯速查
- **绿灯常亮 / 闪烁**：视觉识别正常 / 锁定目标直行或采集中；
- **蓝灯闪烁**：无球连续自转搜寻中；
- **红灯闪烁**：未收到有效目标或异常/保护状态（检查 `/flash/run.log`）。

---

## 4. 刷写、验证与二次开发 SOP（给 AI Agent）

### 4.1 烧录 STM32 固件
1. **确认 11.1V 电池开关已关闭**，仅用 USB 连接电脑与 STM32（`COM8`）。
2. 按住主板 `BOOT` 键上电/复位进入 ISP 模式，使用 FlyMcu / STM32CubeProgrammer / `stm32flash` 烧录 `firmware/car_vision_encoder_20261221.hex`。
3. 烧录完成后**拔掉主板 USB**，再打开 11.1V 电池进行实测。

### 4.2 更新 OpenMV 代码或模型
1. 仅用 USB 连接 OpenMV 与电脑（`COM7`），确保未同时开启主板 USB + 11.1V 电池。
2. 通过 OpenMV IDE 或 Python Raw REPL 将 `openmv/` 下的文件写入 `/flash/`（注意 `ball_fomo.tflite` 文件名固定为 `/flash/ball_fomo.tflite`）。
3. 写入后重启 OpenMV，在新会话中核对：
   - 5 个文件字节数与 SHA256 与上表一致；
   - `/flash/field.on` 存在且无测试标志文件；
   - 串口日志确认 `FOMO_OK=True`、`RAM_FREE > 3.5 MB`。

### 4.3 补充训练 FOMO 模型（当更换新场地/新光照时）
1. 在无球新场地运行 `ml_fomo/collect_empty_spin.py`（5 轮慢速自转自动抓拍空场负样本）。
2. 若需补充有球样本，用 `ml_fomo/label_balls.py` 标注白球/橙球中心点（**严禁混入手机拍摄或非目标场地照片**）。
3. 运行 `ml_fomo/train_fomo.py --epochs 100 --steps-per-epoch 32 --obj-weight 10.0` 导出 `ball_fomo_int8.tflite`，重命名为 `ball_fomo.tflite` 刷入 OpenMV `/flash/`。
