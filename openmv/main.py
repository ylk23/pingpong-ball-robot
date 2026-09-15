import sensor, image, time
from pyb import UART

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_windowing((320, 240))
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
sensor.skip_frames(100)

uart = UART(3, 115200, timeout_char=100)
uart.init(115200, bits=8, parity=None, stop=1)

TH = (0, 100, 0, 19, 18, 40)

while True:
    img = sensor.snapshot()
    blobs = img.find_blobs([TH], pixels_threshold=10, area_threshold=10, merge=True)
    if blobs:
        best = blobs[0]
        for b in blobs:
            if b.pixels > best.pixels:
                best = b
        uart.write("$BALL,1,%d,%d,%d\n" % (best.cx, best.cy, best.area))
    else:
        uart.write("$BALL,0,0,0,0\n")