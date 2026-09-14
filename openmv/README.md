# OpenMV 视觉模块

## 文件说明

| 文件 | 说明 |
|---|---|
| `main.py` | 程序入口 — 初始化摄像头和 UART，每帧检测并发送结果 |
| `ball_detector.py` | 乒乓球检测器 — 颜色阈值分割 + 圆度筛选 |
| `vision_config.py` | 视觉参数配置 — 阈值、面积范围、圆度门限 |

## 通信

- UART3, 115200, 8N1
- 格式: `$BALL,status,cx,cy,area`
- 每 100ms 发送一次
