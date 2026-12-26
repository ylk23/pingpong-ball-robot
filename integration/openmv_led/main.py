# False: OpenMV IDE preview only. True: UART3 pixel frames, no preview.
UART_ENABLE = True

import vision_config as cfg
import detector



def init_leds():
    try:
        from machine import LED
        return LED("LED_RED"), LED("LED_GREEN"), LED("LED_BLUE")
    except (ImportError, TypeError, ValueError, OSError):
        from pyb import LED
        return LED(1), LED(2), LED(3)


def light(leds, mask):
    for i in range(3):
        if mask & (1 << i):
            leds[i].on()
        else:
            leds[i].off()


def visual_color(targets):
    if not targets:
        return 4  # blue
    if len(targets) > 1:
        return 6  # cyan: STM32 lock unknown
    return 2 if abs(targets[0][0] - 160) <= 30 else 3


def transmit(sender, leds, targets, status):
    try:
        sender.send(targets, status)
    except Exception:
        light(leds, 5)
        raise

def main():
    if UART_ENABLE:
        import time
        import communication as link
        leds = init_leds()
        light(leds, 5)
        sender = link.Sender(link.init_uart())
        light(leds, 1)
        last_tx = None
        error_at = None
    try:
        cam = detector.init_camera()
    except Exception:
        if UART_ENABLE:
            transmit(sender, leds, (), link.CAMERA_ERROR)
        raise
    exposure_us = int(getattr(cfg, 'EXPOSURE_US', 20000))
    print('FOMO loaded:', detector._load_fomo()[0] is not None)
    if not UART_ENABLE:
        print('[(cx, cy, color)]  1=white 2=orange 0=unknown')
    frame_no = 0
    while True:
        try:
            img = cam.snapshot()
        except Exception:
            if not UART_ENABLE:
                raise
            targets = ()
            status = link.CAMERA_ERROR
        else:
            frame_no += 1
            if not UART_ENABLE:
                targets, exposure_us = detector.detect(cam, img, frame_no, exposure_us, True)
                print(frame_no, targets)
                continue
            try:
                targets, exposure_us = detector.detect(cam, img, frame_no, exposure_us,
                                                       include_quality=True)
                status = link.VALID
            except Exception:
                targets = ()
                status = link.PROCESS_ERROR
        if last_tx is not None:
            remaining = link.PERIOD_MS - time.ticks_diff(time.ticks_ms(), last_tx)
            if remaining > 0:
                time.sleep_ms(remaining)
        last_tx = time.ticks_ms()
        transmit(sender, leds, targets, status)
        # Non-blocking heartbeat. Errors stay red for at least 500 ms.
        if status != link.VALID:
            error_at = last_tx
        if error_at is not None and time.ticks_diff(last_tx, error_at) < 500:
            light(leds, 1)
        else:
            error_at = None
            light(leds, visual_color(targets) if last_tx % 500 < 350 else 0)


if __name__ == '__main__':
    main()
