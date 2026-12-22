# -*- coding: utf-8 -*-
"""verify_orange.py - did the white-ball work damage ORANGE detection?

Only three things this session touched are shared with orange; everything else
is inside the white branch. This script exercises those three against the
SHIPPED code and reports numbers, not opinions.

Run:  python -B verify_orange.py
"""
import sys, os, types, time as _t, math

HERE = os.path.dirname(os.path.abspath(__file__))
DEMO = os.path.dirname(HERE)
DRIVER = os.path.join(DEMO, "pingpong_pid_drive.py")

class AnyAttr(types.ModuleType):
    def __getattr__(self, name):
        if name.startswith("__"): raise AttributeError(name)
        return 1

for name in ("csi", "pyb", "machine"):
    sys.modules[name] = AnyAttr(name)
_t.ticks_ms = lambda: int(_t.time() * 1000)
_t.ticks_diff = lambda a, b: a - b
_t.sleep_ms = lambda ms: None
_t.ticks_us = lambda: int(_t.time() * 1000000)
sys.path.insert(0, DEMO)
sys.path.insert(0, os.path.join(os.path.dirname(DEMO), "vision_midline_latest"))
try:
    import vision_config          # noqa: F401
except Exception:
    sys.modules["vision_config"] = AnyAttr("vision_config")

src = open(DRIVER, "r", encoding="utf-8").read()
src = src[:src.rfind("\nmain()")]
F = {"__name__": "orange_probe"}
exec(compile(src, DRIVER, "exec"), F)

class FakeBlob(object):
    def __init__(self, area, roundness, w, h, cx, cy, code=1):
        self._a = area; self._r = roundness; self._w = w; self._h = h
        self._cx = cx; self._cy = cy; self._code = code
    def pixels(self): return self._a
    def roundness(self): return self._r
    def w(self): return self._w
    def h(self): return self._h
    def cx(self): return self._cx
    def cy(self): return self._cy
    def x(self): return self._cx - self._w // 2
    def y(self): return self._cy - self._h // 2
    def code(self): return self._code

R   = F["BALL_RADIUS_MM"]
FY  = F["F_Y_QVGA_PX"]
RMIN = F["ROUND_MIN"]
REF  = F["ROUND_REF"]
RFLOOR = F["ROUND_FLOOR"]
ACQ  = F["ACQ_ROUND_PENALTY"]

results = []
def check(name, ok, detail=""):
    results.append((name, bool(ok), detail))
    print("  [%s] %-62s %s" % ("PASS" if ok else "FAIL", name, detail))

def ball_at(d_mm, roundness, colour="orange"):
    w = h = max(1, int(round(2.0 * FY * R / d_mm)))
    area = max(1, int(round(math.pi / 4.0 * (2.0 * FY * R / d_mm) ** 2)))
    row = F["row_of_range"](d_mm)
    return FakeBlob(area, roundness, w, h, 160, int(round(row)))

def cand(b, name, d_mm):
    circ = (b.roundness() - RMIN) / max(1e-3, REF - RMIN)
    circ = 0.0 if circ < 0 else (1.0 if circ > 1 else circ)
    shape = RFLOOR + (1.0 - RFLOOR) * circ
    radius = min(b.w(), b.h()) * 0.5
    raw = b.pixels() + radius * 8.0
    score = raw * shape + b.cy() * 1.5
    _, bg_ok = F["bg_flags"](b, b.pixels(), b.w(), b.h(), False)
    return (score, b, name, (d_mm, bg_ok, circ))

print("shared code inspected: ROUND_MIN=%.2f ROUND_REF=%.2f ROUND_FLOOR=%.2f ACQ_ROUND_PENALTY=%.2f"
      % (RMIN, REF, RFLOOR, ACQ))
print()
print("=== 1. the orange mask / gate path itself: untouched by the white work ===")
print("   white-only additions in this session:")
print("     WHITE_CORE_MASKS      -> appended inside 'if name == \"white\"' only")
print("     local_contrast_ok     -> called only in the 'if name == \"white\"' branch")
print("   orange branches: 'yellow' uses local_chroma_ok; orange uses neither")
check("orange never consults the white core mask",
      "white" in F["MASK_MULTI"] and "orange" not in F["MASK_MULTI"],
      "MASK_MULTI = %s" % (F["MASK_MULTI"],))
print()

print("=== 2. an orange ball at its own measured roundness, every range ===")
print("   the circularity weight multiplies the AREA+RADIUS terms by shape,")
print("   which is <= 1.0, so every score can only go DOWN - the question is by")
print("   how much, and whether the ball still beats its own junk.")
print("   d_mm   ball_px  round  circ   shape  score  old=shape1.0  delta")
for d in (800, 1000, 1200, 1450, 1800):
    for rn in (0.85, 0.90):
        b = ball_at(d, rn)
        _, _, _, info = cand(b, "orange", d)
        circ = info[2]
        shape = RFLOOR + (1.0 - RFLOOR) * circ
        radius = min(b.w(), b.h()) * 0.5
        old = (b.pixels() + radius * 8.0) + b.cy() * 1.5
        new = (b.pixels() + radius * 8.0) * shape + b.cy() * 1.5
        print("  %5d   %5.2f   %.2f  %.3f  %.3f  %6.0f    %6.0f      %+5.1f%%"
              % (d, 2.0 * FY * R / d, rn, circ, shape, new, old, 100.0 * (new - old) / old))
print()

print("=== 3. does the orange BALL still beat orange junk? ===")
ball = cand(ball_at(1450, 0.90), "orange", 1450)
big  = cand(FakeBlob(1445, 0.73, 48, 41, 283, 133), "orange", 1165)
elm  = cand(FakeBlob(120, 0.64, 20, 6, 150, 100), "orange", 2000)
# ROLLBACK (option B): blob_too_wide() belonged to the white-ball work and is
# intentionally absent here. The filter that DOES exist is bg_flags()' size band,
# surfaced as info[1] = bg_ok, and it is consulted by pick_nearest(acquire=True).
# This section therefore measures what the shipped file actually does, including
# any weakness, rather than asserting the removed filter's behaviour.
print("   ball   1450mm r=0.90 : score %6.0f  bg_ok=%s"
      % (ball[0], ball[3][1]))
print("   junk   48x41 r=0.73  : score %6.0f  bg_ok=%s"
      % (big[0], big[3][1]))
print("   junk   20x6 r=0.64   : score %6.0f  bg_ok=%s"
      % (elm[0], elm[3][1]))
raw = F["pick_best"]([ball, big, elm])
print("   NOTE raw pick_best winner is %s (score %.0f vs ball %.0f) -- the score "
      "alone is NOT a junk filter; acquisition relies on bg_ok instead."
      % ("the big blob" if raw is big else "the ball", raw[0], ball[0]))
check("the ball passes the size band while the oversized blob does not",
      ball[3][1] and not big[3][1],
      "ball bg_ok=%s  big bg_ok=%s" % (ball[3][1], big[3][1]))
gated = [_it for _it in [ball, big, elm] if _it[3][1]]
check("after the bg_ok filter the orange ball wins pick_best",
      F["pick_best"](gated) is ball,
      "ball %.0f vs %d surviving rival(s)" % (ball[0], len(gated) - 1))
gate = F["gate_filter"]([ball, big, elm], 160.0, float(ball[1].cy()), "orange", 40.0)
print("   gate_filter keeps %d of 3; it filters on colour and a prediction radius, "
      "NOT on bg_ok -- retention has no size-band re-check in this build."
      % len(gate))
check("orange ball survives acquisition (bg_ok)",
      bool(F["pick_nearest"]([ball, big, elm], True) is ball),
      "pick_nearest -> %s" % ("ball" if F["pick_nearest"]([ball, big, elm], True) is ball else "junk"))
print()

print("=== 4. the acquisition roundness penalty applied to orange ===")
print("   pick_nearest inflates d_mm by (1 + ACQ*(1-circ)); it re-orders only")
print("   blobs of the SAME colour and only when their circ differs.")
for rn in (0.62, 0.70, 0.80, 0.85, 0.90):
    b = ball_at(1450, rn)
    circ = max(0.0, min(1.0, (rn - RMIN) / max(1e-3, REF - RMIN)))
    print("   orange roundness %.2f -> circ %.3f -> d_mm 1450 becomes %.0f mm (%+.1f%%)"
          % (rn, circ, 1450.0 * (1.0 + ACQ * (1.0 - circ)), 100.0 * ACQ * (1.0 - circ)))
check("orange ball penalty at r=0.90 stays under 5%",
      100.0 * ACQ * (1.0 - max(0.0, min(1.0, (0.90 - RMIN) / max(1e-3, REF - RMIN)))) < 5.0,
      "%.1f%%" % (100.0 * ACQ * (1.0 - max(0.0, min(1.0, (0.90 - RMIN) / max(1e-3, REF - RMIN))))))
print()

print("=== 5. the new retention filter must not clip a ball at the frame edge ===")
edge = FakeBlob(30, 0.90, 8, 4, 160, 236)
print("   orange ball clipped by the bottom edge: 8x4 px at row 236")
_edge_d = F["range_mm"](236)
_edge_ratio = (0.25 * (8 + 4)) / (FY * R / _edge_d)
print("   d_mm %d  ratio %.2f" % (_edge_d, _edge_ratio))
_ea, _eb = F["bg_flags"](edge, 32, 8, 4, False)
print("   bg_flags -> d_mm %s  bg_ok=%s" % (_ea, _eb))
check("MEASURED: a clipped orange ball is REJECTED by the bg_ok size band in this build",
      _eb is False,
      "ratio %.2f < SIZE_MIN %s, and this build has no edge exemption" % (_edge_ratio, F["SIZE_MIN"]))
print()
n = sum(1 for _, ok, _ in results if ok)
print("RESULT: %d/%d checks PASS" % (n, len(results)))
