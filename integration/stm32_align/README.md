# STM32 原地视觉对准测试

在本目录运行 .\test.ps1 做电脑端回归测试，运行 .\build.ps1 生成 align_test.hex。依赖相邻的 stm32_target、stm32_vision 和原仓库 CMSIS、启动文件、链接脚本。build.ps1 可用 -Project 指定 stm32_firmware_project 路径。

## 接线与启动

PB11 ← OpenMV P4，PB10 → 原四轮总线，PA9 → 调试串口，PA8 为低电平有效的 KEY1。共地，115200 8N1。只允许主板发送电机命令。上电发一次四轮中位。先架空车轮，确保可以独立切断电机电源。软件停车依赖主循环和总线正常，未实现硬件断电或电机应答确认。

启动标识为 ALIGN-TEST。先确认串口有连续 LOCK。上电按住不启动，待机时按下并松开 KEY1（各稳定至少 25 ms），从松开确认起计时，等下一帧。运行中按键直接停车。没有有效链路时按键不会预约启动。

## 验收

- cx ≤ 144 时 LEFT，左轮后退、右轮前进。cx ≥ 176 时 RIGHT，方向相反。指令幅值 100。核对实际转动使偏差减小。
- cx 进入 145～175 时 DONE 并停车。只判定一帧，观察惯性滑移后的最终偏差。
- HOLD 或 NONE 时 WAIT 并停车。任务仍有效，重见球可自动转动。连续 3 帧未匹配后原目标管理器可改选其他球。
- KEY STOP、RX ERROR、INVALID、VISION TIMEOUT（200 ms）、TASK TIMEOUT（整次任务 6 s，含等待）均退出。分别验证停车与恢复后不自行启动。
- 日志首字段保留最近任务结果，后面的 LOCK 等为实时目标观测。只有 LEFT 和 RIGHT 对应转动。方向、停车、故障退出确认后再落地。

固定幅值与中心带尚待实车验证。未接入直行、拾取、IMU 与编码器。回退静止测试使用 ../firmware/target_static.hex。
