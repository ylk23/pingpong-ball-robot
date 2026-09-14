import sensor, image, time
from ball_detector import BallDetector
from vision_config import VisionConfig
from pyb import UART

def main():
    # ========== 初始化摄像头 ==========
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)       # 320x240
    sensor.set_windowing((320, 240))
    sensor.set_auto_gain(False)             # 关闭自动增益，颜色一致
    sensor.set_auto_whitebal(False)         # 关闭白平衡
    sensor.skip_frames(200)
    clock = time.clock()

    # ========== 初始化 UART ==========
    uart = UART(3, 115200, timeout_char=100)
    uart.init(115200, bits=8, parity=None, stop=1)

    # ========== 初始化检测器 ==========
    config = VisionConfig()
    detector = BallDetector(config)

    print("=== Pingpong Ball Robot - OpenMV ===")
    print(f"Resolution: {sensor.width()}x{sensor.height()}")
    print(f"UART: 115200 8N1")

    while True:
        clock.tick()
        img = sensor.snapshot()

        # 检测乒乓球
        result = detector.detect(img)

        # 构造协议消息并发送
        if result is not None and result["status"] == 1:
            msg = "$BALL,1,{},{},{}\n".format(
                result["cx"], result["cy"], result["area"]
            )
        else:
            msg = "$BALL,0,0,0,0\n"

        uart.write(msg)

        # 调试输出（OpenMV IDE 中查看）
        fps = clock.fps()
        print(f"[{fps:.0f} fps] TX: {msg.strip()}")

        # 如果检测到球，在图像上画圈标注
        if result is not None and result["status"] == 1:
            img.draw_circle(
                result["cx"], result["cy"],
                int((result["area"] / 3.14) ** 0.5),
                color=(255, 0, 0), thickness=2
            )
            img.draw_cross(result["cx"], result["cy"], color=(0, 255, 0))

if __name__ == "__main__":
    main()
