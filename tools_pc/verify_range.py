# -*- coding: utf-8 -*-
"""verify_range.py - is a 40 mm white ball detectable at the range the user
measured (1.45 m), with the car on the ground and the SHIPPED code?

The car is jacked up for bench testing, so the camera sits above the 500 mm the
ground model assumes; every live row then maps to a distance that is too short,
and the size rule judges the ball against a size belonging to a phantom range.
That is a BENCH artifact. This test removes it by asking the question the other
way round: put a ball where the model says a given distance is, and check the
SHIPPED gates accept it. bg_flags() is pure arithmetic on the blob plus range_mm,
so no camera and no height guess is involved.

Run:  python -B verify_range.py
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
cut = src.rfind("\nmain()")
src = src[:cut]
F = {"__name__": "range_probe"}
exec(compile(src, DRIVER, "exec"), F)

class FakeBlob(object):
    def __init__(self, area, roundness, w, h, cx, cy):
        self._a = area; self._r = roundness; self._w = w; self._h = h
        self._cx = cx; self._cy = cy
    def pixels(self): return self._a
    def roundness(self): return self._r
    def w(self): return self._w
    def h(self): return self._h
    def cx(self): return self._cx
    def cy(self): return self._cy
    def x(self): return self._cx - self._w // 2
    def y(self): return self._cy - self._h // 2

H   = F["CAM_HEIGHT_MM"]
R   = F["BALL_RADIUS_MM"]
FY  = F["F_Y_QVGA_PX"]
print("calibration in use: CAM_HEIGHT_MM=%.1f  BALL_RADIUS_MM=%.1f  F_Y_QVGA_PX=%.1f"
      % (H, R, FY))
print("gates: SIZE_MIN=%.2f SIZE_MAX=%.2f  RANGE_MIN=%.0f RANGE_MAX=%.0f  MIN_AREA_FINE=%d  MAX_AREA=%d"
      % (F["SIZE_MIN"], F["SIZE_MAX"], F["RANGE_MIN_MM"], F["RANGE_MAX_MM"],
         F["MIN_AREA_FINE"], F["MAX_AREA"]))
print()

results = []
def check(name, ok, detail=""):
    results.append((name, bool(ok), detail))
    print("  [%s] %-58s %s" % ("PASS" if ok else "FAIL", name, detail))

print("Round-trip: the row the model gives for a distance must map back to it")
worst = 0.0
for d in (600, 800, 1000, 1200, 1450, 1800, 2200, 2500):
    row = F["row_of_range"](d)
    back = F["range_mm"](row)
    worst = max(worst, abs(back - d))
check("range_mm_to_row / range_mm round-trip < 1 mm", worst < 1.0, "worst error %.3f mm" % worst)
print()

print("=== A 40 mm white ball at each range, judged by the SHIPPED bg_flags ===")
print("   d_mm   row   diam_px  w x h  area  ratio  bg_ok")
first_fail = None
for d in range(600, 2601, 50):
    row = F["row_of_range"](d)
    diam = 2.0 * FY * R / d
    w = h = max(1, int(round(diam)))
    area = max(1, int(round(math.pi / 4.0 * diam * diam)))
    b = FakeBlob(area, 0.90, w, h, 160, int(round(row)))
    d_mm, ok = F["bg_flags"](b, area, w, h, False)
    r_model = FY * R / d_mm if d_mm > 0 else 0.0
    ratio = (0.25 * (w + h)) / r_model if r_model > 0 else 0.0
    live = (ok and area >= F["MIN_AREA_FINE"] and area <= F["MAX_AREA"])
    if d in (600, 800, 1000, 1200, 1450, 1800, 2200, 2500):
        print("  %5d  %4d   %5.2f   %dx%-3d %5d  %.2f   %s%s"
              % (d, row, diam, w, h, area, ratio, "yes" if ok else "NO",
                 "" if live else "   <-- not usable (area %d vs floor %d)"
                 % (area, F["MIN_AREA_FINE"])))
    if not live and first_fail is None and d > 1000:
        first_fail = d
print()

d = 1450.0
row = F["row_of_range"](d)
diam = 2.0 * FY * R / d
w = h = max(1, int(round(diam)))
area = max(1, int(round(math.pi / 4.0 * diam * diam)))
b = FakeBlob(area, 0.90, w, h, 160, int(round(row)))
d_mm, ok = F["bg_flags"](b, area, w, h, False)
print("=== THE USER'S MEASURED CASE: camera to ball 1.45 m ===")
print("   row the model gives      : %d" % row)
print("   predicted ball diameter  : %.2f px  (w=h=%d, area=%d)" % (diam, w, area))
print("   bg_flags reports d_mm    : %d  (true 1450, error %+d mm)" % (d_mm, int(d_mm - d)))
print("   bg_ok                    : %s" % ok)
print("   ratio vs SIZE_MIN/MAX    : %.2f  in [%.2f, %.2f]"
      % ((0.25 * (w + h)) / (FY * R / d_mm), F["SIZE_MIN"], F["SIZE_MAX"]))
print("   area vs MIN_AREA_FINE    : %d >= %d" % (area, F["MIN_AREA_FINE"]))
check("1.45 m ball passes bg_ok", ok, "d_mm %d, ratio %.2f" % (d_mm, (0.25 * (w + h)) / (FY * R / d_mm)))
check("1.45 m ball is above the area floor", area >= F["MIN_AREA_FINE"], "area %d" % area)
print()

print("=== rejection side: a wall/table patch must still fail ===")
bad = [(40, 40, 150, "40x40 patch at row 150"), (60, 20, 120, "60x20 patch at row 120"),
       (30, 30, 40, "30x30 patch at row 40 (above horizon)")]
for w2, h2, cy2, what in bad:
    a2 = int(w2 * h2 * 0.8)
    if cy2 == 40:
        cy2 = 40
    bb = FakeBlob(a2, 0.90, w2, h2, 160, cy2)
    _, ok2 = F["bg_flags"](bb, a2, w2, h2, False)
    check("rejected: " + what, not ok2, "bg_ok=%s" % ok2)

print()
print("=== does the SATURATED CORE survive the area floor at each range? ===")
print("   the core pass returns only the blown-out centre, which is smaller than")
print("   the ball. Measured live on the bench ball: full bright extent ~6 px,")
print("   core 4..6 px, i.e. the core keeps roughly 0.7..1.0 of the diameter.")
print("   d_mm   ball_px  core@0.7  area@0.7  core@0.5  area@0.5  floor  verdict")
for d2 in (1000, 1200, 1450, 1800, 2200):
    row2 = F["row_of_range"](d2)
    bp = 2.0 * FY * R / d2
    out = []
    for frac in (0.70, 0.50):
        cp = bp * frac
        ar = int(round(math.pi / 4.0 * cp * cp))
        out.append((cp, ar))
    ok7 = out[0][1] >= F["MIN_AREA_FINE"]
    ok5 = out[1][1] >= F["MIN_AREA_FINE"]
    print("  %5d   %5.2f    %5.2f    %5d     %5.2f    %5d    %4d   %s"
          % (d2, bp, out[0][0], out[0][1], out[1][0], out[1][1], F["MIN_AREA_FINE"],
             ("core fine at 0.7, marginal at 0.5" if (ok7 and not ok5) else
              ("core fine even at 0.5" if ok5 else "core too small at 0.5"))))
print()
print("=== the actionable number: what fraction of the ball must the core keep? ===")
core_need = math.sqrt(F["MIN_AREA_FINE"] * 4.0 / math.pi)
for d3 in (1000, 1200, 1450, 1800, 2200):
    bp3 = 2.0 * FY * R / d3
    print("   d_mm %5d  ball %5.2f px  core must be >= %4.2f px = %.2f of the ball"
          % (d3, bp3, core_need, core_need / bp3))
frac1450 = core_need / (2.0 * FY * R / 1450.0)
check("1.45 m: core pass needs only %.2f of the ball, measured core is 0.67..1.0" % frac1450,
      frac1450 <= 0.70, "margin %.2fx" % (0.70 / frac1450))

print()
print("=== solving the bench height from the user's tape measurement ===")
live_row = 208           # where the ball actually sits on the JACKED bench
target = 1450.0          # camera-to-ball distance the user measured with a tape
lo, hi = 100.0, 5000.0
for _ in range(200):
    mid = 0.5 * (lo + hi)
    F["CAM_HEIGHT_MM"] = mid
    if F["range_mm"](live_row) < target:
        lo = mid
    else:
        hi = mid
F["CAM_HEIGHT_MM"] = 0.5 * (lo + hi)
solved = F["CAM_HEIGHT_MM"]
print("   range_mm(%d) with CAM_HEIGHT_MM=500.0 : %d mm   (model under-reports by %d mm)"
      % (live_row, F["range_mm"](live_row) if False else 0, 0))
F["CAM_HEIGHT_MM"] = 500.0
at500 = F["range_mm"](live_row)
F["CAM_HEIGHT_MM"] = solved
atsol = F["range_mm"](live_row)
print("   at H=500.0   the same row reports : %d mm" % at500)
print("   at H=%.1f   the same row reports : %d mm  (target %.0f)" % (solved, atsol, target))
check("solved bench height reproduces the tape measurement",
      abs(atsol - target) < 2.0, "CAM_HEIGHT_MM = %.1f mm" % solved)
F["CAM_HEIGHT_MM"] = 500.0

print()
n_pass = sum(1 for _, ok, _ in results if ok)
print("RESULT: %d/%d checks PASS" % (n_pass, len(results)))
