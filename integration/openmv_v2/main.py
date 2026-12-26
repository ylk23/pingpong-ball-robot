# False: OpenMV IDE preview only. True: UART3 pixel frames, no preview.
UART_ENABLE = False

import vision_config as cfg
import detector


def main():
    if UART_ENABLE:
        import time
        import communication as link
        sender = link.Sender(link.init_uart())
        last_tx = None
    try:
        cam = detector.init_camera()
    except Exception:
        if UART_ENABLE:
            sender.send((), link.CAMERA_ERROR)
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
        sender.send(targets, status)


if __name__ == '__main__':
    main()
