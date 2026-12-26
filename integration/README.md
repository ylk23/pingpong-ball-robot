# 捡球机器人联调交接手册

本分支使用 OpenMV H7 Plus 识别乒乓球，KPZ32 STM32F103C8T6 负责选球、对准、控制四轮和计程。**建议先复现连续捡球，再单独排查 IMU。** 仓库根目录保留旧版程序、训练集及工具，联调入口都在本目录。

## 1. 首次接车

1. 备份板上文件。将 [openmv_v2](openmv_v2) 里的 detector.py、communication.py、vision_config.py、ball_fomo.tflite 放在相机 /flash 根目录，启动脚本使用 [openmv_led/main.py](openmv_led/main.py)。只保留一个 main.py。模型元数据供查阅。openmv_v2/main.py 默认仅预览，不发串口。请勿混用仓库根目录的旧版 openmv/main.py。
2. 在 IDE 确认 FOMO loaded 为 True。蓝闪表示无球，绿闪表示单球偏差不超过 30 px，黄闪表示单球偏离，青闪表示多球。红色提示初始化或视觉异常，紫色提示串口初始化或发送异常。相机无法得知主板锁定及停车原因。
3. STM32 首选 [continuous_test.hex](firmware/continuous_test.hex)。只想核对数据可先用 [vision_rx.hex](firmware/vision_rx.hex)。刷写会覆盖当前固件。预编译文件校验见 [SHA256SUMS](firmware/SHA256SUMS)。
4. 沿用实车供电方式，主板电池供电和 USB 供电分开。独立供电模块共地，两板 5V 输出不并接。先架空确认轮向和 KEY1 停车，落地前准备独立断电手段和足够净空。没有避障功能。上电待机，按下松开 KEY1 启动，运行中再按退出。**短暂停车可能自动起步**，靠近前先停止任务。
5. 先正前方单球，再左右偏置，最后双球。连续版每轮停 500 ms，用新帧重新选球。连续空帧 2 秒、完成 5 次动作或总时长 120 秒退出。计数表示动作完成，未通过传感器确认入仓。自动搜球版在 2 秒无球后会主动左转。

## 2. 接线

| 接口 | 主板 | 外设与注意事项 |
|---|---|---|
| 视觉 | PB11 USART3 RX | OpenMV P4 TX，共地，P5 不接 |
| 四轮总线 | PB10 USART3 TX | 仅主板发运动指令 |
| USB 调试 | PA9 / PA10 USART1 | 115200 8N1 |
| IMU | PA2 TX / PA3 RX USART2 | 分别接 IMU RX / TX，沿用实车 5V 和 GND |
| 左前 / 右前编码器 | PA0/PA1 TIM2，PA6/PA7 TIM3 | 方向修正 -1 / +1 |
| 启停 / 工作灯 | PA8 / PB13 | KEY1 按下为低，NLED 低电平亮 |

所有串口均为 115200 8N1。接线调整前断电。电池运行无法查看 USB 日志时用灯光及卷尺验收。

## 3. 源码和固件对照

| 工程 | 固件 | 用途 |
|---|---|---|
| [stm32_continuous](stm32_continuous) | [continuous_test](firmware/continuous_test.hex) | 已通过实车连续捡球，推荐基线 |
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

## 6. 下一项工作：定位 IMU 通信故障

当前实车可连续捡球，但空场启动和捡完后都不能自动搜索。主板待机和尝试搜索后均为两闪。详见 [灯码表](stm32_search_led/README.md)。两闪表示近期 1.5 秒接收计数未增长，不能仅凭模块电源灯确认通信。

独立测试曾打印 rx=36、err=12、FE=12、ORE=0、drop=0、req=6、frames=0、euler=0，首字节 00 A4 10 26 00 4E 00 A4。独立程序在剔除错误前统计字节，整合驱动剔除后统计。两次测试的供电和时序也可能不同。已观察到帧格式错误，尚未确定根因。

1. 记录供电方式和模块端电压。断电检查共地、IMU TX 到 PA3、IMU RX 到 PA2。核对模块输出模式及速率。过去 USB 单独供电曾不足。
2. 用独立固件检查 rx、FE、euler 和 yaw。断电后暂断 PA2 到 IMU RX，对照自动上报情况，测试后恢复。无自动上报时不能仅凭断开后无数据判定硬件故障。
3. 确认有效欧拉角持续更新、手动左转 yaw 正向变化。搜索版要求欧拉角不超过 500 ms，驱动无持续上报时每 1000 ms 尝试请求，不能用仅有字节或应答代替有效姿态。不要绕过保护。
4. 空场标记起始朝向，验证 2 秒无球后原地左转、累计 360° 停车，单轮 25 秒超时。搜索中发现球停 500 ms，再用新帧确认，若消失则保留累计角继续搜索。明显超过一圈立即急停。通过后再测试侧方球。定位、返航和全场遍历尚未验收。
