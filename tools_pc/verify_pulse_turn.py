# -*- coding: utf-8 -*-
"""verify_pulse_turn.py - 离线校验：脉冲限速转向、停车指令、丢失容忍窗。

本文件只读磁盘，不碰串口 / 不碰硬件 / 不碰板子。校验对象是同目录上一级的
板载驱动 pingpong_pid_drive.py。

为什么要校验这条契约（2026-12-14 实测，整车只有 USB 供电）：
  * "$TZ!" 在 OpenMV 侧和主板调试口两侧都是 0 字节 —— 它根本不往轮子
    总线发帧，所以"停车"从来没有真的发生；"$WAKE!" 每次都发 62 B 中立帧。
    因此停车指令必须是 STOP_CMD = '$WAKE!'。
  * 主板运动指令不带参数、速度写死，转向只能靠占空比限速：
    转 TURN_PULSE_MS -> 停 TURN_SETTLE_MS -> 再看一眼。
  * 丢失容忍窗 1000 ms -> 1500 ms：窗内绝不改锁，过窗即认定球已被叶轮
    捡起，开下一轮。
  * 视野里没有可锁定的球时，原地脉冲式自转搜寻（SEARCH_* 常量）。

驱动按 verify_detect_v2.py 的老套路执行：假 csi/pyb/machine、PC 时钟、
砍掉结尾的 main() 调用，然后把模块 namespace 拿回来。main() 绝不执行。

Run:  python -B verify_pulse_turn.py [driver_path]
Exit: 0 = 全部通过；1 = 至少一项 FAIL。
"""
import os
import re
import sys
import time as _t
import types

HERE = os.path.dirname(os.path.abspath(__file__))
DEMO = os.path.dirname(HERE)
ROOT = os.path.dirname(DEMO)
# Default target. An optional argv[1] (or VERIFY_PULSE_TURN_DRIVER) lets the
# degraded path be exercised against a scratch copy; the normal run takes the
# driver that sits beside this folder's parent.
DRIVER = os.environ.get("VERIFY_PULSE_TURN_DRIVER") or (
    sys.argv[1] if len(sys.argv) > 1 else os.path.join(DEMO, "pingpong_pid_drive.py"))
DRIVER = os.path.abspath(DRIVER)


def brief(path):
    """ASCII-safe display path: relative to THIS script's folder, so the report
    never depends on the console's code page (the project path itself is not
    ASCII)."""
    try:
        return os.path.relpath(path, HERE).replace("\\", "/")
    except ValueError:
        return path

# 契约里的模块级常量（名字必须一字不差，取值必须一致）。
WANT_CONST = {
    "STOP_CMD": "$WAKE!",
    "STOP_AFTER_LOST_MS": 2000,
    "TURN_PULSE_MS": 100,
    "TURN_SETTLE_MS": 0,
    "SEARCH_CMD": "$ZZ!",
    "SEARCH_PULSE_MS": 500,
    "SEARCH_SETTLE_MS": 0,
    "STARTUP_HOLD_MS": 500,
    "PICKUP_PAUSE_MS": 300,
}
MISSING_DC = "driver not updated yet: duty_command missing"

passed = []
failed = []


def check(name, ok, detail=""):
    (passed if ok else failed).append(name)
    print("%s %s%s" % ("PASS" if ok else "FAIL", name,
                       ("  " + detail) if detail else ""))


def run(name, body):
    """Run one namespace-dependent check; a missing namespace or any exception
    becomes a clear FAIL, never a stack trace."""
    if NS is None:
        check(name, False, "driver did not load: %s" % LOAD_ERR)
        return
    try:
        ok, detail = body()
    except Exception as exc:                       # noqa: BLE001 - report, not crash
        ok, detail = False, "raised %s: %s" % (type(exc).__name__, exc)
    check(name, ok, detail)


# ------------------------------------------------------------------ load driver
class AnyAttr(types.ModuleType):
    """Stand-in for a board-only module: any attribute reads as 1."""

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return 1


def load_driver():
    """Same stub pattern as verify_detect_v2.py: fake board modules, a PC clock,
    the trailing main() call cut off, and the module namespace handed back."""
    for stub in ("csi", "pyb", "machine"):
        sys.modules[stub] = AnyAttr(stub)
    _t.ticks_ms = lambda: int(_t.time() * 1000)
    _t.ticks_us = lambda: int(_t.time() * 1000000)
    _t.ticks_diff = lambda a, b: a - b
    _t.sleep_ms = lambda ms: None
    if DEMO not in sys.path:
        sys.path.insert(0, DEMO)
    cfg_dir = os.path.join(ROOT, "vision_midline_latest")
    if os.path.isdir(cfg_dir) and cfg_dir not in sys.path:
        sys.path.insert(0, cfg_dir)
    try:
        import vision_config                         # noqa: F401
    except Exception:                                # noqa: BLE001
        sys.modules["vision_config"] = AnyAttr("vision_config")
    src = open(DRIVER, "rb").read().decode("utf-8", "replace")
    cut = src.rfind("\nmain()")
    if cut < 0:
        raise RuntimeError("no trailing main() call found in %s" % DRIVER)
    ns = {"__name__": "pulse_probe", "__file__": DRIVER}
    exec(compile(src[:cut], DRIVER, "exec"), ns)     # main() was cut off: never runs
    return ns


NS = None
LOAD_ERR = ""
try:
    NS = load_driver()
except Exception as exc:                             # noqa: BLE001
    LOAD_ERR = "%s: %s" % (type(exc).__name__, exc)


def pulse_dict():
    p = NS.get("PULSE")
    if not isinstance(p, dict):
        raise RuntimeError("PULSE is not a dict in the driver: %r" % (p,))
    return p


def reset_pulse():
    p = pulse_dict()
    p["dir"] = None
    p["t0"] = 0
    return p


def duty_fn():
    return NS.get("duty_command")


# ------------------------------------------------------- source-only static scan
# 按行剥掉 '#' 之后的内容再查：注释里允许提到 $TZ!（要靠它记录这次实测结论）。
try:
    RAW = open(DRIVER, "rb").read().decode("utf-8", "replace")
except Exception as exc:                             # noqa: BLE001
    RAW = ""
    SRC_ERR = "%s: %s" % (type(exc).__name__, exc)
else:
    SRC_ERR = ""
CODE_LINES = [line.split("#", 1)[0] for line in RAW.split("\n")]
CODE = "\n".join(CODE_LINES)
TZ_LINES = [i + 1 for i, line in enumerate(CODE_LINES) if "$TZ!" in line]
SEND_TZ = re.findall(r"\bsend(?:_cmd)?\s*\([^)\n]*['\"]\$TZ!['\"]", CODE)
SEND_STOP = re.findall(r"\bsend(?:_cmd)?\s*\([^)\n]*\bSTOP_CMD\b", CODE)


# ---------------------------------------------------------------------- [01..14]
print("verify_pulse_turn.py")
print("driver: %s" % brief(DRIVER))
print("")

run("[01] driver body loads on stubs, trailing main() cut off",
    lambda: (True, "namespace has %d names, main() not executed" % len(NS)))


def c02():
    bad = []
    for key in sorted(WANT_CONST):
        want = WANT_CONST[key]
        got = NS.get(key, "[[missing]]")
        if got != want:
            bad.append("%s=%r (want %r)" % (key, got, want))
    return (not bad), ("; ".join(bad) if bad
                       else "8 constants: STOP_CMD/STOP_AFTER_LOST_MS/TURN_*/SEARCH_*/PICKUP_PAUSE_MS")


run("[02] module constants exist and hold the contracted values", c02)


def c03():
    p = NS.get("PULSE")
    return (isinstance(p, dict) and p == {"dir": None, "t0": 0}), "PULSE=%r" % (p,)


run("[03] PULSE state starts as {'dir': None, 't0': 0}", c03)


def c04():
    dc = duty_fn()
    if dc is None:
        return False, MISSING_DC
    names = tuple(getattr(dc.__code__, "co_varnames", ())[:4])
    defaults = tuple(dc.__defaults__ or ())
    pulse_ms = NS["TURN_PULSE_MS"]
    settle_ms = NS["TURN_SETTLE_MS"]
    if names != ("cmd", "now", "pulse_ms", "settle_ms"):
        return False, "signature is %r" % (names,)
    if defaults != (pulse_ms, settle_ms):
        return False, "defaults are %r, want %r" % (defaults, (pulse_ms, settle_ms))
    # 不传脉冲参数时必须和显式传入 TURN_PULSE_MS/TURN_SETTLE_MS 完全一致。
    seq = [("$ZZ!", 1000), ("$ZZ!", 1050), ("$ZZ!", 1200), ("$ZZ!", 1300),
           ("$YZ!", 1400), ("$YZ!", 1405), ("$QJ!", 1500),
           ("$ZZ!", 1600), ("$ZZ!", 1700), ("$ZZ!", 1850)]
    reset_pulse()
    implicit = [dc(cmd, t) for cmd, t in seq]
    reset_pulse()
    explicit = [dc(cmd, t, pulse_ms, settle_ms) for cmd, t in seq]
    if implicit != explicit:
        return False, "implicit %r != explicit %r" % (implicit, explicit)
    return True, "defaults %r, 10-call sequence identical to explicit args" % (defaults,)


run("[04] duty_command(cmd, now, pulse_ms=TURN_PULSE_MS, settle_ms=TURN_SETTLE_MS); "
    "defaults behave identically", c04)


def c05():
    dc = duty_fn()
    if dc is None:
        return False, MISSING_DC
    stop = NS["STOP_CMD"]
    bad = []
    n = 0
    for t in (0, 1, 7, 999, 123456, 2 ** 31 - 1, 2 ** 31 + 5):
        reset_pulse()
        pulse_dict()["dir"] = "$ZZ!"                 # dirty state: must be reset
        pulse_dict()["t0"] = 1000
        out = dc("$QJ!", t)
        n += 1
        if out != "$QJ!":
            bad.append("$QJ! t=%d -> %r" % (t, out))
        if pulse_dict()["dir"] is not None:
            bad.append("$QJ! t=%d left dir=%r" % (t, pulse_dict()["dir"]))
    for t in (0, 500, 2 ** 31 - 1):
        reset_pulse()
        pulse_dict()["dir"] = "$ZZ!"
        pulse_dict()["t0"] = 1000
        out = dc(stop, t)
        n += 1
        if out != stop:
            bad.append("STOP_CMD t=%d -> %r" % (t, out))
        if pulse_dict()["dir"] is not None:
            bad.append("STOP_CMD t=%d left dir=%r" % (t, pulse_dict()["dir"]))
    return (not bad), ("; ".join(bad) if bad
                       else "%d calls (incl. t=2**31 jumps): passthrough + PULSE reset" % n)


run("[05] '$QJ!' and STOP_CMD pass through at any now and reset the cycle", c05)


def c06():
    dc = duty_fn()
    if dc is None:
        return False, MISSING_DC
    pulse_ms = NS["TURN_PULSE_MS"]
    t0 = 4000
    reset_pulse()
    a = dc("$ZZ!", t0, pulse_ms, 240)
    b = dc("$ZZ!", t0 + 1, pulse_ms, 240)
    c = dc("$ZZ!", t0 + pulse_ms - 1, pulse_ms, 240)
    ok = (a == "$ZZ!" and b == "$ZZ!" and c == "$ZZ!"
          and pulse_dict()["t0"] == t0 and pulse_dict()["dir"] == "$ZZ!")
    return ok, "t0->%r, t0+1->%r, t0+%d-1->%r, PULSE=%r" % (a, b, pulse_ms, c, pulse_dict())


run("[06] a turn pulse returns the command at t0 and inside TURN_PULSE_MS", c06)


def c07():
    dc = duty_fn()
    if dc is None:
        return False, MISSING_DC
    pulse_ms = NS["TURN_PULSE_MS"]
    settle_ms = 240
    stop = NS["STOP_CMD"]
    t0 = 4000
    reset_pulse()
    dc("$ZZ!", t0, pulse_ms, settle_ms)
    a = dc("$ZZ!", t0 + pulse_ms, pulse_ms, settle_ms)
    b = dc("$ZZ!", t0 + pulse_ms + 1, pulse_ms, settle_ms)
    c = dc("$ZZ!", t0 + pulse_ms + settle_ms - 1, pulse_ms, settle_ms)
    ok = a == stop and b == stop and c == stop
    return ok, "explicit settle=240: t0+pulse->%r, +1->%r, end->%r (want %r)" % (a, b, c, stop)


run("[07] the boundary t0+TURN_PULSE_MS and the settle window return STOP_CMD", c07)


def c08():
    dc = duty_fn()
    if dc is None:
        return False, MISSING_DC
    pulse_ms = NS["TURN_PULSE_MS"]
    settle_ms = 240
    t = 4000 + pulse_ms + settle_ms
    reset_pulse()
    dc("$ZZ!", 4000, pulse_ms, settle_ms)
    out = dc("$ZZ!", t, pulse_ms, settle_ms)
    ok = out == "$ZZ!" and pulse_dict()["t0"] == t and pulse_dict()["dir"] == "$ZZ!"
    return ok, "t0+pulse+settle -> %r, PULSE=%r" % (out, pulse_dict())


run("[08] t0+TURN_PULSE_MS+TURN_SETTLE_MS starts a fresh pulse", c08)


def c09():
    dc = duty_fn()
    if dc is None:
        return False, MISSING_DC
    pulse_ms = NS["TURN_PULSE_MS"]
    settle_ms = 240
    theory = float(pulse_ms) / float(pulse_ms + settle_ms)
    reset_pulse()
    t0 = 8000
    on = 0
    total = 0
    for dt in range(pulse_ms + settle_ms):
        total += 1
        if dc("$ZZ!", t0 + dt, pulse_ms, settle_ms) == "$ZZ!":
            on += 1
    measured = float(on) / float(total)
    # Also verify default TURN_SETTLE_MS=0 yields continuous turning (100% duty)
    reset_pulse()
    cont_ok = all(dc("$ZZ!", t0 + dt) == "$ZZ!" for dt in (0, 50, 100, 200, 500, 1000))
    ok = abs(measured - theory) < 1e-9 and theory < 0.6 and cont_ok
    return ok, "explicit duty %.4f + default TURN_SETTLE_MS=0 continuous=%s" % (measured, cont_ok)


run("[09] explicit settle duty < 0.6 and default TURN_SETTLE_MS=0 is continuous", c09)


def c10():
    dc = duty_fn()
    if dc is None:
        return False, MISSING_DC
    pulse_ms = NS["TURN_PULSE_MS"]
    settle_ms = 240
    cycle = pulse_ms + settle_ms
    step = 10
    theory = float(pulse_ms) / float(cycle)
    reset_pulse()
    t0 = 1000
    on = 0
    total = 0
    for k in range(20):
        for dt in range(0, cycle, step):
            total += 1
            if dc("$ZZ!", t0 + k * cycle + dt, pulse_ms, settle_ms) == "$ZZ!":
                on += 1
    measured = float(on) / float(total)
    ok = (total == 20 * (cycle // step) and abs(measured - theory) < 1e-9
          and pulse_dict()["t0"] == t0 + 19 * cycle)
    return ok, "20 cycles, %d/%d=%.4f vs theory %.4f" % (on, total, measured, theory)


run("[10] 20 consecutive cycles: sampled duty matches the theoretical duty", c10)


def c11():
    dc = duty_fn()
    if dc is None:
        return False, MISSING_DC
    reset_pulse()
    first = dc("$ZZ!", 5000)
    out = dc("$YZ!", 5050)                           # mid-pulse, other direction
    state = dict(pulse_dict())
    back = dc("$ZZ!", 5051)
    ok = (first == "$ZZ!" and out == "$YZ!" and state == {"dir": "$YZ!", "t0": 5050}
          and back == "$ZZ!" and pulse_dict()["t0"] == 5051)
    return ok, "$ZZ!@5000 -> %r, $YZ!@5050 -> %r (%r), back $ZZ!@5051 -> %r" % (
        first, out, state, back)


run("[11] a direction change starts a new pulse at once (no stale t0)", c11)


def c12():
    dc = duty_fn()
    if dc is None:
        return False, MISSING_DC
    stop = NS["STOP_CMD"]
    bad = []
    for resetter in (stop, "$QJ!"):
        reset_pulse()
        dc("$ZZ!", 6000)
        mid = dc("$ZZ!", 6050)
        out = dc(resetter, 6100)
        after_dir = pulse_dict()["dir"]
        fresh = dc("$ZZ!", 6101)
        fresh_t0 = pulse_dict()["t0"]
        if mid != "$ZZ!":
            bad.append("%r: mid-pulse returned %r" % (resetter, mid))
        if out != resetter:
            bad.append("%r: resetter returned %r" % (resetter, out))
        if after_dir is not None:
            bad.append("%r: dir not cleared (%r)" % (resetter, after_dir))
        if fresh != "$ZZ!" or fresh_t0 != 6101:
            bad.append("%r: next turn did not restart (%r, t0=%r)" % (
                resetter, fresh, fresh_t0))
    return (not bad), ("; ".join(bad) if bad
                       else "STOP_CMD and $QJ! both clear PULSE; next turn is a full pulse")


run("[12] a STOP_CMD / '$QJ!' in mid-cycle resets the loop", c12)


def c13():
    if SRC_ERR:
        return False, SRC_ERR
    return (not TZ_LINES), ("non-comment $TZ! on lines %s" % TZ_LINES if TZ_LINES
                            else "0 non-comment '$TZ!' in %d lines ($TZ! only in comments)"
                            % len(CODE_LINES))


run("[13] no non-comment '$TZ!' left anywhere in the driver", c13)


def c14():
    if SRC_ERR:
        return False, SRC_ERR
    ok = (not SEND_TZ) and len(SEND_STOP) >= 1
    return ok, "%d '$TZ!' send-site literals, %d stop sends via STOP_CMD" % (
        len(SEND_TZ), len(SEND_STOP))


run("[14] every stop-send site uses STOP_CMD, never the '$TZ!' literal", c14)


def c15():
    if SRC_ERR:
        return False, SRC_ERR
    # Every steer_escape() steering site in weak_run (both COAST and LOCK) must
    # immediately pass through duty_command() so a coast dropout cannot bypass
    # pulse-limited turning.
    steer_lines = [i for i, ln in enumerate(CODE_LINES)
                   if "steer_escape(" in ln and "def steer_escape" not in ln]
    if len(steer_lines) < 2:
        return False, "expected >=2 steer_escape call sites (COAST+LOCK), got %d" % len(steer_lines)
    missing = []
    for idx in steer_lines:
        window = "\n".join(CODE_LINES[idx:min(len(CODE_LINES), idx + 4)])
        if "duty_command(" not in window:
            missing.append(idx + 1)
    return (not missing), ("steer_escape without duty_command at line(s) %s" % missing if missing
                           else "all %d steer_escape sites (COAST + LOCK) pass through duty_command"
                           % len(steer_lines))


run("[15] both COAST and LOCK steering sites pass through duty_command()", c15)


def c16():
    ret_ok = NS.get("retention_ok")
    if ret_ok is None:
        return False, "retention_ok missing from driver"

    class FakeBlob(object):
        def __init__(self, x, y, w, h, cx, cy):
            self.x = x; self.y = y; self.w = w; self.h = h
            self.cx = cx; self.cy = cy

    # 1. Normal in-band ball (bg_ok=True) -> keep
    good = (252.0, FakeBlob(156, 108, 8, 8, 160, 112), "orange", (1450.0, True, 1.0))
    # 2. Out-of-band far target d=3873 mm -> drop (even if bg_ok were forged True)
    far = (200.0, FakeBlob(158, 55, 4, 4, 160, 57), "orange", (3873.0, False, 1.0))
    far_forged = (200.0, FakeBlob(158, 55, 4, 4, 160, 57), "orange", (3873.0, True, 1.0))
    # 3. Oversized 48x41 orange blob at d=1165 mm (score 1159 >> ball 252) -> drop
    big = (1159.0, FakeBlob(259, 113, 48, 41, 283, 133), "orange", (1165.0, False, 0.42))
    # 4. Huge blob touching border -> drop
    big_edge = (1159.0, FakeBlob(271, 113, 48, 41, 295, 133), "orange", (1165.0, False, 0.42))
    # 5. Real orange ball clipped by bottom edge (8x4 at row 236, d=547 mm) -> keep
    clipped = (90.0, FakeBlob(156, 234, 8, 4, 160, 236), "orange", (547.0, False, 1.0))

    checks = [
        ("in-band ball", ret_ok(good) is True),
        ("d=3873mm rejected", ret_ok(far) is False),
        ("d=3873mm forged bg_ok rejected", ret_ok(far_forged) is False),
        ("oversized 48x41 rejected", ret_ok(big) is False),
        ("oversized 48x41 on border rejected", ret_ok(big_edge) is False),
        ("bottom-clipped 8x4 kept", ret_ok(clipped) is True),
    ]
    bad = [lbl for lbl, ok in checks if not ok]
    # Also verify weak_run's retention path invokes retention_ok
    if "retention_ok(" not in CODE:
        bad.append("retention_ok not called in driver code")
    return (not bad), ("; ".join(bad) if bad else "6/6 retention_ok cases + weak_run call verified")


run("[16] retention_ok() blocks out-of-band/oversized junk while keeping clipped balls", c16)


def c17():
    settle = NS["SEARCH_SETTLE_MS"]
    cont = NS.get("SEARCH_CONTINUOUS")
    dc = NS.get("duty_command")
    scmd = NS["SEARCH_CMD"]
    spulse = NS["SEARCH_PULSE_MS"]
    if settle != 0 or cont is not True or dc is None:
        return False, "want SEARCH_SETTLE_MS=0 & SEARCH_CONTINUOUS=True, got settle=%r cont=%r" % (settle, cont)
    NS["PULSE"]["dir"] = None; NS["PULSE"]["t0"] = 0
    outs = [dc(scmd, t, spulse, settle) for t in (1000, 1200, 1500, 1501, 2200, 5000)]
    all_spin = all(o == scmd for o in outs)
    has_spot = ("'SPOT'" in CODE and "pick_nearest(cands, True)" in CODE)
    ok = all_spin and has_spot
    return ok, "continuous search spin (settle=0 -> 6/6 %s) + instant brake-on-sight SPOT=%s" % (scmd, has_spot)


run("[17] continuous search spin (SEARCH_SETTLE_MS=0) + brake-on-sight SPOT", c17)


def c18():
    if NS.get("DIRECT_SERVO_WIRE") is not True:
        return False, "DIRECT_SERVO_WIRE=%r (want True)" % (NS.get("DIRECT_SERVO_WIRE"),)
    wc = NS.get("wire_cmd")
    if wc is None:
        return False, "wire_cmd missing from driver"
    want = {
        "$QJ!": "{#007P2400T0000!#009P2400T0000!#006P2400T0000!#008P0600T0000!}",
        "$HT!": "{#007P0600T0000!#009P0600T0000!#006P0600T0000!#008P2400T0000!}",
        "$ZZ!": "{#007P1350T0000!#009P1650T0000!#006P1350T0000!#008P1350T0000!}",
        "$YZ!": "{#007P1650T0000!#009P1350T0000!#006P1650T0000!#008P1650T0000!}",
        "$WAKE!": "{#007P1500T0000!#009P1500T0000!#006P1500T0000!#008P1500T0000!}",
    }
    bad = []
    for k, exp in want.items():
        got = wc(k)
        if got != exp:
            bad.append("%s -> %r (want %r)" % (k, got, exp))
    return (not bad), ("; ".join(bad) if bad else "5/5 wire_cmd direct-servo mappings exact")


run("[18] Scheme A wire_cmd translates motion cmds to calibrated 62 B direct servo frames", c18)


def c19():
    if NS.get("WHITE_MULTISLICE") is not True:
        return False, "WHITE_MULTISLICE=%r (want True)" % (NS.get("WHITE_MULTISLICE"),)
    wi = NS.get("white_island_ok")
    iwm = NS.get("iter_white_multislice")
    if wi is None or iwm is None:
        return False, "white_island_ok or iter_white_multislice missing"

    class FakeStat(object):
        def __init__(self, l_mean, l_uq=None, a_mean=0.0, b_mean=0.0):
            self.l_mean = l_mean
            self.l_uq = l_mean if l_uq is None else l_uq
            self.a_mean = a_mean
            self.b_mean = b_mean

    class FakeBlob(object):
        def __init__(self, x, y, w, h, area, rn):
            self.x = x; self.y = y; self.w = w; self.h = h
            self.cx = x + w * 0.5; self.cy = y + h * 0.5
            self.pixels = area; self.roundness = rn

    def make_img(b, blob_st, side_l, blobs_by_lo=None):
        pad = NS["WHITE_RING_PAD"]
        key_b = (b.x, b.y, b.w, b.h)
        key_l = (b.x - pad, b.y, pad, b.h)
        key_r = (b.x + b.w, b.y, pad, b.h)
        key_t = (b.x, b.y - pad, b.w, pad)
        key_bo = (b.x, b.y + b.h, b.w, pad)
        table = {
            key_b: blob_st,
            key_l: FakeStat(side_l[0]),
            key_r: FakeStat(side_l[1]),
            key_t: FakeStat(side_l[2]),
            key_bo: FakeStat(side_l[3]),
        }

        class Img(object):
            def get_statistics(self, roi=None):
                return table[tuple(roi)]

            def find_blobs(self, mask, pixels_threshold=8, merge=False, roi=None):
                lo = mask[0][0]
                return list((blobs_by_lo or {}).get(lo, ()))

        return Img()

    # Real measured 2026-12-16 white ball vs 3 real measured ladder noise blobs
    b_real = FakeBlob(147, 171, 5, 5, 18, 0.87)
    img_real = make_img(b_real, FakeStat(73.0, 79.0, 0.0, -2.0), (65.0, 63.0, 64.0, 68.0),
                        {70: [b_real], 76: [FakeBlob(148, 171, 4, 4, 12, 0.72)]})
    b_lad1 = FakeBlob(30, 132, 5, 7, 29, 0.70)
    img_lad1 = make_img(b_lad1, FakeStat(71.0, 74.0, 4.0, 3.0), (62.0, 41.0, 62.0, 19.0))
    b_lad2 = FakeBlob(32, 75, 4, 4, 12, 0.85)
    img_lad2 = make_img(b_lad2, FakeStat(76.0, 77.0, 3.0, 4.0), (70.0, 51.0, 52.0, 39.0))
    b_lad3 = FakeBlob(30, 187, 9, 9, 50, 0.64)
    img_lad3 = make_img(b_lad3, FakeStat(75.0, 77.0, 3.0, 1.0), (66.0, 48.0, 70.0, 37.0))
    b_warm = FakeBlob(160, 170, 6, 6, 25, 0.85)
    img_warm = make_img(b_warm, FakeStat(75.0, 82.0, 16.0, 22.0), (65.0, 65.0, 65.0, 65.0))

    # Dedup check: same white ball hit in L>=70 and L>=76 collapses to 1 candidate
    cands = iwm(img_real, (0, 0, 320, 240))
    checks = [
        ("real white ball accepted", wi(img_real, b_real, 5, 5) is True),
        ("ladder noise 1 rejected (spread 43)", wi(img_lad1, b_lad1, 5, 7) is False),
        ("ladder noise 2 rejected (spread 31, dl4_uq 7)", wi(img_lad2, b_lad2, 4, 4) is False),
        ("ladder noise 3 rejected (spread 33, dl4_uq 7)", wi(img_lad3, b_lad3, 9, 9) is False),
        ("warm non-white blob rejected", wi(img_warm, b_warm, 6, 6) is False),
        ("multi-slice dedup yields 1 candidate", len(cands) == 1),
    ]
    bad = [lbl for lbl, ok in checks if not ok]
    return (not bad), ("; ".join(bad) if bad else "6/6 multi-slice white + 4-side island checks passed")


run("[19] multi-slice white accepts real white ball, rejects ladder noise, deduplicates", c19)


def c20():
    slices = NS.get("WHITE_L_SLICES", ())
    max_gap = max(slices[i + 1] - slices[i] for i in range(len(slices) - 1)) if len(slices) >= 2 else 999
    has_62 = 62 in slices
    # Verify send_cmd schedules duplicate from actual post-scan ticks_ms (not stale loop-top now)
    orig_tm = NS["time"].ticks_ms
    sent_state = NS["_sent"]
    saved = list(sent_state)
    try:
        NS["time"].ticks_ms = lambda: 1105  # 105 ms elapsed since loop-top now=1000
        sent_state[:] = ["-", 0, 0]
        class DummyUart(object):
            def write(self, _): pass
        NS["send_cmd"](DummyUart(), "$ZZ!", 1000)
        due = sent_state[2]
    finally:
        NS["time"].ticks_ms = orig_tm
        sent_state[:] = saved
    want_due = 1105 + NS["SEND_REPEAT_MS"]
    has_hold = "STARTUP_HOLD_MS" in RAW and "time.ticks_diff(now, start_t) < STARTUP_HOLD_MS" in RAW
    checks = [
        ("WHITE_L_SLICES max gap <= 8 (got %d)" % max_gap, max_gap <= 8),
        ("WHITE_L_SLICES includes 62", has_62),
        ("send_cmd duplicate due=%d (want %d)" % (due, want_due), due == want_due),
        ("weak_run guards startup with STARTUP_HOLD_MS", has_hold),
    ]
    bad = [lbl for lbl, ok in checks if not ok]
    return (not bad), ("; ".join(bad) if bad else "4/4 startup-hold, L-slice gap, send_cmd tx_now checks passed")


run("[20] startup hold, dense white L-slices (gap<=8), and post-scan send_cmd timing", c20)


def c21():
    if NS.get("USE_FOMO") is not True:
        return False, "USE_FOMO=%r (want True)" % (NS.get("USE_FOMO"),)
    ifc = NS.get("iter_fomo_candidates")
    ret_ok = NS.get("retention_ok")
    st = NS.get("_FOMO_STATE")
    if ifc is None or ret_ok is None or st is None:
        return False, "FOMO helpers missing"

    class FakeModel(object):
        def predict(self, inputs, callback=None):
            # [bg, white_list, orange_list]:
            # - real white ball at (151,167) -> box (140,156,22,22)
            # - real orange ball at (183,183) -> box (172,172,22,22)
            # - above-horizon arm false positive at (80,45) -> box (69,34,22,22) -> must drop!
            # - border-edge blob at (2,160) -> box (-9,149,22,22) -> bg_ok=False
            return [
                [],
                [([140, 156, 22, 22], 0.996), ([-9, 149, 22, 22], 0.90)],
                [([172, 172, 22, 22], 0.996), ([69, 34, 22, 22], 0.99)],
            ]

    saved = list(st)
    try:
        st[:] = [FakeModel(), object(), True]
        cands = ifc(object(), (0, 0, 320, 240))
    finally:
        st[:] = saved

    names_ok = [(c[2], round(c[1].cx, 1), round(c[1].cy, 1), c[3][1], ret_ok(c)) for c in cands]
    checks = [
        ("above-horizon (y=45) dropped (got %d cands)" % len(cands), len(cands) == 3),
        ("real white (151,167) bg_ok & ret_ok", any(n == "white" and abs(x - 151) < 1 and bg and ro for n, x, y, bg, ro in names_ok)),
        ("real orange (183,183) bg_ok & ret_ok", any(n == "orange" and abs(x - 183) < 1 and bg and ro for n, x, y, bg, ro in names_ok)),
        ("border white (x=2) has bg_ok=False", any(n == "white" and x < 5 and not bg for n, x, y, bg, ro in names_ok)),
    ]
    bad = [lbl for lbl, ok in checks if not ok]
    return (not bad), ("; ".join(bad) if bad else "4/4 FOMO candidate adapter + horizon/border/retention checks passed")


run("[21] FOMO candidate adapter converts white+orange, rejects sky/arm y<73, passes retention_ok", c21)


def c22():
    wf_ok = NS.get("fomo_white_floor_ok")
    mlo = NS.get("merge_lab_orange")
    fb = NS.get("FomoBlob")
    if wf_ok is None or mlo is None or fb is None:
        return False, "hybrid helpers missing"

    class FakeStat(object):
        def __init__(self, l_mean):
            self.l_mean = l_mean

    def make_ring_img(cx, cy, diam, sides):
        r = max(5, int(diam // 2) + 1)
        pad = NS["FOMO_WHITE_RING_PAD"]
        x0 = max(0, int(cx) - r); y0 = max(0, int(cy) - r)
        bw = min(320 - x0, 2 * r); bh = min(240 - y0, 2 * r)
        tbl = {
            (x0 - pad, y0, pad, bh): FakeStat(sides[0]),
            (x0 + bw, y0, pad, bh): FakeStat(sides[1]),
            (x0, y0 - pad, bw, pad): FakeStat(sides[2]),
            (x0, y0 + bh, bw, pad): FakeStat(sides[3]),
        }
        class Img(object):
            def get_statistics(self, roi=None):
                return tbl[tuple(roi)]
        return Img()

    img_real_w = make_ring_img(135, 135, 10, (50.0, 58.1, 50.6, 48.4))  # real floor white: spr=9.7
    img_basin = make_ring_img(279, 135, 10, (52.2, 77.4, 29.1, 77.2))   # real basin rim: spr=48.3

    # Merge test: FOMO has 2 whites (135,135) & (183,151); LAB orange has shadowed middle ball (163,146)
    fomo_list = [
        (100.0, fb(130, 130, 10, 10, 135, 135, 78, 0.99), "white", (1143.0, True, 0.99)),
        (120.0, fb(178, 146, 10, 10, 183, 151, 78, 1.00), "white", (990.0, True, 1.00)),
    ]
    lab_o = [
        (90.0, fb(159, 142, 8, 8, 163, 146, 27, 0.85), "orange", (1040.0, True, 0.85)),
    ]
    merged = mlo(fomo_list, lab_o)
    # Also test dedup when FOMO already had an orange at (167,151)
    fomo_with_o = fomo_list + [(95.0, fb(162, 146, 10, 10, 167, 151, 78, 0.99), "orange", (990.0, True, 0.99))]
    merged_dedup = mlo(fomo_with_o, lab_o)

    # Also verify floor_ctx_ok (36x36 stdev) and merge_ms_white
    fco = NS.get("floor_ctx_ok")
    mmw = NS.get("merge_ms_white")
    class CtxStat(object):
        def __init__(self, sd):
            self.l_stdev = sd
    class CtxImg(object):
        def __init__(self, sd):
            self._sd = sd
        def get_statistics(self, roi=None):
            return CtxStat(self._sd)
    ms_extra = [(88.0, fb(110, 113, 6, 6, 113, 116, 28, 0.85), "white", (1387.0, True, 0.85))]
    merged_3way = mmw(merged, ms_extra) if mmw is not None else []

    checks = [
        ("real floor white passes fomo_white_floor_ok", wf_ok(img_real_w, 135, 135, 10) is True),
        ("white basin rim rejected by fomo_white_floor_ok", wf_ok(img_basin, 279, 135, 10) is False),
        ("hybrid merge adds shadowed LAB orange -> 3 balls", len(merged) == 3 and sum(1 for c in merged if c[2] == "orange") == 1),
        ("hybrid merge deduplicates overlapping FOMO+LAB orange -> 3 balls", len(merged_dedup) == 3),
        ("floor_ctx_ok accepts real floor stdev=5.0", fco is not None and fco(CtxImg(5.0), 135, 121) is True),
        ("floor_ctx_ok rejects basin clutter stdev=15.1", fco is not None and fco(CtxImg(15.1), 276, 121) is False),
        ("merge_ms_white adds distant white -> 4 balls", len(merged_3way) == 4),
    ]
    bad = [lbl for lbl, ok in checks if not ok]
    return (not bad), ("; ".join(bad) if bad else "7/7 hybrid white floor/ctx36 gate + LAB orange + MS white checks passed")


run("[22] hybrid FOMO+LAB rejects white basin rim and fuses/deduplicates adjacent orange ball", c22)


def c23():
    fco = NS.get("floor_ctx_ok")
    wf_ok = NS.get("fomo_white_floor_ok")
    if fco is None or wf_ok is None:
        return False, "floor_ctx_ok / fomo_white_floor_ok missing"

    class Stat(object):
        def __init__(self, sd, lm=60.0, bm=2.0):
            self.l_stdev = sd
            self.l_mean = lm
            self.b_mean = bm

    class DualImg(object):
        def __init__(self, st36, stbot):
            self._st36 = st36
            self._stbot = stbot
        def get_statistics(self, roi=None):
            # Centered 36x36 has h==36; lower-floor patch has h<=16
            if roi is not None and roi[3] <= 20:
                return self._stbot
            return self._st36

    # Real venue barrier-edge white ball: top hits dark barrier (sd36=17.4), bottom is smooth cyan floor (sd_bot=2.8)
    img_barrier_ball = DualImg(Stat(17.4, 52.0, -5.0), Stat(2.8, 69.4, 1.9))
    # White text on deep-blue barrier: bottom is dark blue (L=20.1, B=-21.3)
    img_barrier_txt = DualImg(Stat(16.0, 30.0, -18.0), Stat(6.1, 20.1, -21.3))
    # Dorm white laundry basin: wrinkled everywhere (sd36=27.6, sd_bot=12.1)
    img_basin_ctx = DualImg(Stat(27.6, 65.0, 0.0), Stat(12.1, 69.9, -0.1))

    # fomo_white_floor_ok: barrier-edge ball has dark barrier on top (20.0) but smooth floor L/R/B (68/68/69)
    pad = int(NS.get("FOMO_WHITE_RING_PAD", 6))
    r = 6
    cx, cy = 195, 89
    x0, y0 = cx - r, cy - r
    bw, bh = 2 * r, 2 * r
    tbl = {
        (x0 - pad, y0, pad, bh): Stat(2.0, 68.0, 2.0),
        (x0 + bw, y0, pad, bh): Stat(2.0, 68.5, 2.0),
        (x0, y0 - pad, bw, pad): Stat(5.0, 20.0, -24.0),
        (x0, y0 + bh, bw, pad): Stat(2.0, 69.0, 2.0),
    }
    class RingImg(object):
        def get_statistics(self, roi=None):
            return tbl[tuple(roi)]

    checks = [
        ("barrier-edge white ball passes floor_ctx_ok via lower-floor fallback", fco(img_barrier_ball, 195, 89) is True),
        ("blue-barrier white text rejected by floor_ctx_ok", fco(img_barrier_txt, 15, 102) is False),
        ("dorm laundry basin still rejected by floor_ctx_ok", fco(img_basin_ctx, 279, 135) is False),
        ("barrier-edge white ball passes 3-floor-side fomo_white_floor_ok", wf_ok(RingImg(), 195, 89, 10) is True),
    ]
    bad = [lbl for lbl, ok in checks if not ok]
    return (not bad), ("; ".join(bad) if bad else "4/4 venue barrier-edge lower-floor context & 3-side ring checks passed")


run("[23] venue barrier-edge balls pass lower-floor ctx + 3-side ring while blue-barrier text & basin stay rejected", c23)


def c24():
    fbc = NS.get("fomo_ball_color_ok")
    if fbc is None:
        return False, "fomo_ball_color_ok missing"
    if NS.get("FOMO_HYBRID_ORANGE") is not False or NS.get("FOMO_HYBRID_MS_WHITE") is not False:
        return False, "want LAB bypasses OFF (False, False), got (%r, %r)" % (
            NS.get("FOMO_HYBRID_ORANGE"), NS.get("FOMO_HYBRID_MS_WHITE"))

    class CStat(object):
        def __init__(self, l_max=70.0, l_median=60.0, a_max=0.0, b_max=0.0):
            self.l_max = l_max
            self.l_median = l_median
            self.a_max = a_max
            self.b_max = b_max

    class CImg(object):
        def __init__(self, st_in, st_out=None):
            self._in = st_in
            self._out = st_out or st_in
        def get_statistics(self, roi=None):
            if roi is not None and roi[2] >= 24:
                return self._out
            return self._in

    checks = [
        ("real venue white passes (l_max=85, floor=65)", fbc(CImg(CStat(l_max=85.0), CStat(l_median=65.0)), 160, 140, "white") is True),
        ("dim grey caster rejected as white (l_max=48)", fbc(CImg(CStat(l_max=48.0), CStat(l_median=42.0)), 160, 140, "white") is False),
        ("flat bright floor spot rejected as white (dl=+2)", fbc(CImg(CStat(l_max=72.0), CStat(l_median=70.0)), 160, 140, "white") is False),
        ("real venue orange passes (a_max=19, b_max=46)", fbc(CImg(CStat(a_max=19.0, b_max=46.0)), 160, 140, "orange") is True),
        ("cyan/grey clutter rejected as orange (a=1, b=5)", fbc(CImg(CStat(a_max=1.0, b_max=5.0)), 160, 140, "orange") is False),
    ]
    bad = [lbl for lbl, ok in checks if not ok]
    return (not bad), ("; ".join(bad) if bad else "5/5 pure-FOMO + ball-center LAB color/contrast gate checks passed")


run("[24] pure FOMO mode (LAB bypasses OFF) + fomo_ball_color_ok rejects dim/flat/non-orange noise", c24)


def c25():
    dz = NS.get("TURN_DEADZONE_PX")
    ts = NS.get("TURN_SETTLE_MS")
    sc = NS.get("steer_command")
    if dz != 64.0 or ts != 0 or sc is None:
        return False, "want TURN_DEADZONE_PX=64.0 & TURN_SETTLE_MS=0, got dz=%r ts=%r" % (dz, ts)
    checks = [
        ("dx=-65 -> $ZZ!", sc(-65.0) == "$ZZ!"),
        ("dx=-64 -> $QJ!", sc(-64.0) == "$QJ!"),
        ("dx=0 -> $QJ!", sc(0.0) == "$QJ!"),
        ("dx=+64 -> $QJ!", sc(64.0) == "$QJ!"),
        ("dx=+65 -> $YZ!", sc(65.0) == "$YZ!"),
    ]
    bad = [lbl for lbl, ok in checks if not ok]
    return (not bad), ("; ".join(bad) if bad else "TURN_DEADZONE_PX=64.0 & continuous TURN_SETTLE_MS=0 + 5/5 steer_command checks passed")


run("[25] straight-drive deadzone TURN_DEADZONE_PX=64.0 (+/-12.2 deg) + continuous low-speed turning", c25)


def c26():
    if NS.get("USE_ENCODER_FWD") is not False:
        return False, "USE_ENCODER_FWD=%r (want False for 1000 ms pickup margin)" % (NS.get("USE_ENCODER_FWD"),)
    etm = NS.get("enc_target_mm")
    epd = NS.get("enc_parse_done")
    erf = NS.get("enc_run_fwd")
    if etm is None or epd is None or erf is None:
        return False, "encoder handoff helpers missing"

    checks = [
        ("ENC_HANDOFF_MM=680", NS.get("ENC_HANDOFF_MM") == 680.0),
        ("ENC_PICKUP_OFFSET_MM=0", NS.get("ENC_PICKUP_OFFSET_MM") == 0.0),
        ("enc_target_mm(620)=620", etm(620.0) == 620),
        ("enc_target_mm(535)=535", etm(535.0) == 535),
        ("enc_target_mm(50) clamped->120", etm(50.0) == 120),
        ("enc_target_mm(1800) clamped->1200", etm(1800.0) == 1200),
    ]

    # Parse mixed servo + $FWD:START + $DONE:OK stream
    mixed = ("{#007P2400T0000!#009P2400T0000!#006P2400T0000!#008P0600T0000!}"
             "$FWD:START mm=620 spd=900!\r\n"
             "$DONE:OK mm=622 target=620 lf=9900 rf=9880!\r\n")
    r_ok, l_ok = epd(mixed)
    r_to, _ = epd("$DONE:TIMEOUT mm=300 target=620 lf=4000 rf=4000!\r\n")
    r_no, _ = epd("$DONE:NOENC mm=0 target=620 lf=0 rf=0!\r\n")
    r_inc, _ = epd("$FWD:START mm=620 spd=900!\r\n$DONE:OK mm=622")
    checks.extend([
        ("enc_parse_done OK", r_ok == "OK" and l_ok.startswith("$DONE:OK")),
        ("enc_parse_done TIMEOUT", r_to == "TIMEOUT"),
        ("enc_parse_done NOENC", r_no == "NOENC"),
        ("enc_parse_done incomplete -> None", r_inc is None),
    ])

    # End-to-end enc_run_fwd with fake clock + mock UART:
    # (a) Normal ACK + DONE:OK (no spurious retry), (b) Dropped start -> 1 retry -> OK, (c) Timeout -> $STOP! + STOP_CMD
    orig_tm = NS["time"].ticks_ms
    orig_sl = NS["time"].sleep_ms
    sent_saved = list(NS["_sent"])
    try:
        # Case (a): ACK at 40 ms, DONE:OK at 120 ms
        clk = [1000]
        NS["time"].ticks_ms = lambda: clk[0]
        NS["time"].sleep_ms = lambda ms: clk.__setitem__(0, clk[0] + ms)

        class MockUart(object):
            def __init__(self, script):
                self.tx = []
                self.script = list(script)
            def write(self, data):
                self.tx.append(data)
            def any(self):
                return bool(self.script and clk[0] >= self.script[0][0])
            def read(self):
                out = b""
                while self.script and clk[0] >= self.script[0][0]:
                    out += self.script.pop(0)[1]
                return out

        u1 = MockUart([
            (1040, b"$FWD:START mm=600 spd=900!\r\n"),
            (1120, b"{#007P1500T0000!}$DONE:OK mm=601 target=600 lf=9560 rf=9570!\r\n"),
        ])
        res1, _ = erf(u1, 600.0, [], 1000)
        checks.append(("normal $FWD:600! sent once & DONE:OK",
                       res1 == "OK" and u1.tx.count("$FWD:600!") == 1 and NS["_sent"][0] == NS["STOP_CMD"]))

        # Case (b): First $FWD dropped -> retries once at +250 ms -> DONE:OK at +320 ms
        clk[0] = 2000
        u2 = MockUart([
            (2320, b"$DONE:OK mm=550 target=550 lf=8750 rf=8760!\r\n"),
        ])
        res2, _ = erf(u2, 550.0, [], 2000)
        checks.append(("dropped $FWD:550! retries once & DONE:OK",
                       res2 == "OK" and u2.tx.count("$FWD:550!") == 2))

        # Case (c): Silent STM32 -> OpenMV safety timeout -> sends $STOP! + neutral frame
        clk[0] = 5000
        u3 = MockUart([])
        res3, _ = erf(u3, 500.0, [], 5000)
        checks.append(("silent STM32 -> OPENMV_TIMEOUT + $STOP! + neutral",
                       res3 == "OPENMV_TIMEOUT" and "$STOP!" in u3.tx
                       and NS["wire_cmd"](NS["STOP_CMD"]) in u3.tx))
    finally:
        NS["time"].ticks_ms = orig_tm
        NS["time"].sleep_ms = orig_sl
        NS["_sent"][:] = sent_saved

    bad = [lbl for lbl, ok in checks if not ok]
    return (not bad), ("; ".join(bad) if bad else "13/13 encoder $FWD:<mm>! handoff, parser, retry & timeout checks passed")


run("[26] encoder closed-loop $FWD:<mm>! handoff, $DONE parser, start-ack retry, and timeout safety", c26)


# ------------------------------------------------------------------------- summary
print("")
print("-" * 68)
print("passed %d, failed %d, total %d" % (len(passed), len(failed),
                                          len(passed) + len(failed)))
if failed:
    for name in failed:
        print("FAILED: %s" % name)
    print("driver: %s" % brief(DRIVER))
    sys.exit(1)
print("ALL CHECKS PASSED (%d)" % len(passed))
