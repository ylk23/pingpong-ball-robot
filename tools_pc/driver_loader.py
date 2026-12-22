"""driver_loader.py - load pingpong_pid_drive.py on the PC, unchanged.

The Dec-01 board scripts already used this trick: read the driver source, cut
everything from the final top-level main() call onwards, exec the rest into a
namespace, and then call the driver's OWN functions. This file just wraps that
pattern so the audit harness and the static verifier share one loader.

It also supplies the two things the driver cannot get on a PC:
    * a csi module stub (omv_emu.CSI),
    * a virtual time module, because weak_run() is an infinite loop driven by
      time.ticks_ms()/sleep_ms().

Pure ASCII. No hardware access.
"""

import os
import sys
import types

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

import omv_emu                                            # noqa: E402

ROOT = omv_emu.ROOT
CFG_DIR = omv_emu.CFG_DIR
DRIVER_PATH = os.path.join(ROOT, "01_代码", "demo", "pingpong_pid_drive.py")
BACKUP_PATH = os.path.join(ROOT, "01_代码", "demo", "backup",
                           "pingpong_pid_drive_20261201.py")


class FakeTime(object):
    """Virtual millisecond clock: identical API surface to machine.time."""

    def __init__(self, start_ms=1000):
        self.t = int(start_ms)

    def ticks_ms(self):
        return int(self.t)

    def ticks_us(self):
        return int(self.t) * 1000

    def ticks_cpu(self):
        return int(self.t) * 1000

    def ticks_diff(self, a, b):
        return int(a) - int(b)

    def ticks_add(self, a, b):
        return int(a) + int(b)

    def sleep_ms(self, ms):
        self.t += int(ms)

    def sleep_us(self, us):
        self.t += max(1, int(us) // 1000)

    def advance(self, ms):
        self.t += int(round(ms))


class FakeUART(object):
    """Records every mainboard command with the virtual time it was sent."""

    def __init__(self, clock=None):
        self.clock = clock
        self.log = []

    def write(self, data):
        if isinstance(data, bytes):
            data = data.decode("ascii", "ignore")
        t = self.clock.ticks_ms() if self.clock is not None else -1
        self.log.append((t, str(data)))
        return len(data)


class FakeLED(object):
    def __init__(self, n):
        self.n = n
        self.state = 0

    def on(self):
        self.state = 1

    def off(self):
        self.state = 0

    def toggle(self):
        self.state = 0 if self.state else 1


def install_fake_csi():
    """Register an importable 'csi' module that serves emulated frames."""
    mod = types.ModuleType("csi")
    mod.CSI = omv_emu.CSI
    mod.RGB565 = omv_emu.RGB565
    mod.GRAYSCALE = omv_emu.GRAYSCALE
    mod.QVGA = omv_emu.QVGA
    mod.VGA = omv_emu.VGA
    sys.modules["csi"] = mod
    return mod


def load_vision_config():
    """Import the project's vision_config from vision_midline_latest."""
    if CFG_DIR not in sys.path:
        sys.path.insert(0, CFG_DIR)
    # The project trap: a stale module cache makes the test read old values.
    sys.modules.pop("vision_config", None)
    import vision_config
    return vision_config


def read_driver_source(path=DRIVER_PATH):
    with open(path, "rb") as fh:
        raw = fh.read()
    return raw.decode("ascii")


def load_driver(path=DRIVER_PATH, clock=None, collect_print=None):
    """exec the driver body (everything before the final main() call).

    Returns the namespace dict. ns['time'] is a FakeTime and ns['print'] is the
    collector (or the real print). main() is NOT run: the caller decides which
    driver function to exercise.
    """
    install_fake_csi()
    load_vision_config()
    src = read_driver_source(path)
    cut = src.rfind("main()")
    if cut < 0:
        raise RuntimeError("no top-level main() call found in %s" % path)
    body = src[:cut]
    ns = {"__name__": "pingpong_driver_pc", "__file__": path}
    exec(compile(body, path, "exec"), ns)
    clk = clock if clock is not None else FakeTime()
    ns["time"] = clk
    out = []
    if collect_print is not None:
        def _p(*args):
            out.append(" ".join(str(a) for a in args))
        ns["print"] = _p
    ns["_pc_clock"] = clk
    ns["_pc_lines"] = out
    return ns


def make_leds():
    return [FakeLED(1), FakeLED(2), FakeLED(3)]
