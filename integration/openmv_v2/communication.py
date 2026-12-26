"""OpenMV -> STM32, 115200 8N1. All multibyte fields little endian."""
import struct

MAX_TARGETS = 10
VALID = 1
TRUNCATED = 2
CAMERA_ERROR = 4
PROCESS_ERROR = 8
PERIOD_MS = 50


def init_uart():
    try:
        from machine import UART
        return UART(3, 115200, bits=8, parity=None, stop=1)
    except (ImportError, TypeError, ValueError, OSError):
        from pyb import UART
        return UART(3, 115200, bits=8, parity=None, stop=1)


def crc16_modbus(data, start, end):
    crc = 0xFFFF
    for i in range(start, end):
        crc ^= data[i]
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def pack_frame(buf, seq, targets, status=VALID):
    # Optional fourth field is internal detection quality, never transmitted.
    n = len(targets) if status == VALID else 0
    if n > MAX_TARGETS:
        targets = sorted(targets, key=lambda t: -t[3] if len(t) > 3 else 0)
        n = MAX_TARGETS
        status |= TRUNCATED
    buf[0] = 0xAA
    buf[1] = 0x55
    buf[2] = 4 + 5 * n
    struct.pack_into('<HBB', buf, 3, seq, status, n)
    pos = 7
    for i in range(n):
        t = targets[i]
        struct.pack_into('<HHB', buf, pos, t[0], t[1], t[2])
        pos += 5
    struct.pack_into('<H', buf, pos, crc16_modbus(buf, 2, pos))
    return pos + 2


class Sender:
    def __init__(self, uart):
        self.uart = uart
        self.seq = 0
        self.buf = bytearray(9 + 5 * MAX_TARGETS)
        self.view = memoryview(self.buf)

    def send(self, targets, status=VALID):
        size = pack_frame(self.buf, self.seq, targets, status)
        if self.uart.write(self.view[:size]) != size:
            raise OSError('Incomplete UART frame')
        self.seq = (self.seq + 1) & 0xFFFF
