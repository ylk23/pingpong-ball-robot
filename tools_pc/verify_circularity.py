# -*- coding: utf-8 -*-
"""verify_circularity.py - does the 2026-12-11 circularity weight really re-rank?

Runs the REAL scoring code out of pingpong_pid_drive.py: the module is executed
with the hardware imports stubbed and the trailing main() stripped, then fake
blobs are pushed through the shipped iter_gated_blobs(). The numbers below
therefore come from the file on disk, not from a copy of its formula.

Run:  python -B verify_circularity.py
"""
import sys, os, types, time as _t

HERE = os.path.dirname(os.path.abspath(__file__))
DEMO = os.path.dirname(HERE)
DRIVER = os.path.join(DEMO, "pingpong_pid_drive.py")

# ---- stub the MicroPython modules so the module body can execute on CPython ----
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
# vision_config.py lives beside demo/ locally, not inside it.
sys.path.insert(0, os.path.join(os.path.dirname(DEMO), "vision_midline_latest"))
try:
    import vision_config          # noqa: F401
except Exception:
    sys.modules["vision_config"] = AnyAttr("vision_config")

src = open(DRIVER, "r", encoding="utf-8").read()
cut = src.rfind("\nmain()")
assert cut > 0, "could not strip the trailing main() call"
src = src[:cut]

ns = {"__name__": "circularity_probe"}
exec(compile(src, DRIVER, "exec"), ns)   # main() never runs: it was stripped

F = ns
ROUND_MIN = F["ROUND_MIN"]
try:
    ROUND_REF = F["ROUND_REF"]; ROUND_FLOOR = F["ROUND_FLOOR"]
    ACQ = F["ACQ_ROUND_PENALTY"]
except KeyError:
    print("FATAL: the circularity constants are not in the driver"); sys.exit(1)

results = []
def check(name, ok, detail=""):
    results.append((name, bool(ok), detail))
    print("  [%s] %s%s" % ("PASS" if ok else "FAIL", name, ("  -- " + detail) if detail else ""))

# ---- fake blob / fake image -------------------------------------------------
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

class FakeImage(object):
    def __init__(self, blobs): self._b = blobs
    def find_blobs(self, mask, pixels_threshold=0, merge=True, roi=None):
        return list(self._b)

# Geometry-independent gates: give every shape the same fill and aspect so that
# ONLY roundness differs between the ball and the noise.
def blob_for(area, roundness, cx, cy):
    side = int(round((float(area) / 0.72) ** 0.5))
    return FakeBlob(area, roundness, side, side, cx, cy)

# ---- neutralise the image-touching helpers (they need a real sensor frame) ---
F["bg_flags"] = lambda b, area, w, h, dark=False: (1000.0, True)
REAL_CONTRAST = F["local_contrast_ok"]   # keep the shipped one for check 6
F["local_contrast_ok"] = lambda img, b, w, h: True
F["local_chroma_ok"] = lambda img, b, w, h: True
F["dark_side_ok"] = lambda img, b, w, h: True

MASK = (((0, 0, 0, 0, 0, 0),))
ORANGE = [("orange", (MASK,))]

def scan(blobs):
    return list(F["iter_gated_blobs"](FakeImage(blobs), ORANGE, (0, 0, 320, 240)))

def old_score(area, cy, radius):
    return area + cy * 1.5 + radius * 8.0     # the pre-2026-12-11 formula

print("=== constants in the shipped file ===")
print("    ROUND_MIN=%.2f  ROUND_REF=%.2f  ROUND_FLOOR=%.2f  ACQ_ROUND_PENALTY=%.2f"
      % (ROUND_MIN, ROUND_REF, ROUND_FLOOR, ACQ))
print("    measured ball 0.85..0.93   measured junk 0.24..0.58")
print()

print("=== 1. the HARD gate is untouched ===")
junk58 = scan([blob_for(900, 0.58, 160, 120)])
check("junk at roundness 0.58 still REJECTED by the orange gate",
      len(junk58) == 0, "got %d candidates" % len(junk58))
ball = scan([blob_for(320, 0.90, 160, 120)])
check("ball at roundness 0.90 still ACCEPTED", len(ball) == 1)
print()

print("=== 2. the reported bug: fat noise vs the real ball, both in frame ===")
ones = scan([blob_for(320, 0.90, 150, 120), blob_for(900, 0.63, 170, 120)])
check("both candidates survive the gates", len(ones) == 2, "got %d" % len(ones))
if len(ones) == 2:
    new_best = F["pick_best"](ones)
    new_is_ball = abs(new_best[0] - ones[0][0]) < 1e-9
    ob = old_score(320, 120, 12); on = old_score(900, 120, 17)
    check("NEW score picks the ROUND BALL", new_is_ball,
          "scores ball=%.1f noise=%.1f" % (ones[0][0], ones[1][0]))
    check("OLD formula picked the NOISE (the bug reproduced)", on > ob,
          "old ball=%.1f old noise=%.1f" % (ob, on))
print()

print("=== 3. how big must noise be before it outranks the ball? ===")
BALL_A = 320.0
def score_of(area, roundness, cy=120.0):
    span = ROUND_REF - ROUND_MIN
    circ = max(0.0, min(1.0, (roundness - ROUND_MIN) / span))
    shape = ROUND_FLOOR + (1.0 - ROUND_FLOOR) * circ
    radius = ((area / 0.72) ** 0.5) * 0.5
    return (area + radius * 8.0) * shape + cy * 1.5
ball_score = score_of(BALL_A, 0.90)
print("    the ball scores %.1f (area 320, roundness 0.90)" % ball_score)
for r in (0.62, 0.63, 0.65, 0.70, 0.75, 0.80):
    lo, hi = 1.0, 40000.0
    for _ in range(60):
        mid = (lo + hi) * 0.5
        if score_of(mid, r) < ball_score: lo = mid
        else: hi = mid
    print("      noise roundness %.2f -> only outranks the ball above area %5.0f px"
          " (= %.2fx the ball)" % (r, lo, lo / BALL_A))
print()

print("=== 4. acquisition: junk nearer, ball farther, same colour ===")
cands = scan([blob_for(900, 0.63, 150, 120), blob_for(320, 0.90, 180, 120)])
def rebuild(item, d_mm):
    return (item[0], item[1], item[2], (d_mm, True, F["cand_circ"](item)))
A = rebuild(cands[0], 900.0)    # the junk patch is 300 mm NEARER
B = rebuild(cands[1], 1200.0)   # the ball is farther
win = F["pick_nearest"]([A, B], True)
check("a round ball at 1200 mm beats a barely-round patch at 900 mm", win is B,
      "the junk range is inflated to %.0f mm"
      % (900.0 * (1.0 + ACQ * (1.0 - F["cand_circ"](A)))))
win2 = F["pick_nearest"]([rebuild(cands[0], 600.0), B], True)
check("a MUCH nearer patch (600 mm) still wins: nearest still decides", win2 is not B)
print()

print("=== 5. cand_circ never raises on a legacy / short info tuple ===")
ok = True
for bad in ((1.0, 2, "orange", (100.0, True)), (1.0, 2, "orange", (100.0, True, 0.5)),
            (1.0, 2, "orange")):
    try:
        F["cand_circ"](bad)
    except Exception as e:
        ok = False; print("      raised: %s" % e)
check("legacy short info tuples handled", ok,
      "a missing weight reads as 1.0 = full credit, i.e. the old behaviour")
print()

print("=== 6. white bright-pass polarity: the REAL local_contrast_ok ===")
class St(object):
    def __init__(self, v): self.v = v
    def l_mean(self): return self.v
def probe_img(b, l_blob, l_ring):
    key = (b.x(), b.y(), b.w(), b.h())
    class Im(object):
        def get_statistics(self, roi=None):
            return St(l_ring if (roi is None or tuple(roi) != key) else l_blob)
    return Im()
bright = blob_for(320, 0.90, 160, 120)      # ball L 140 on a ring of 118
darker = blob_for(320, 0.90, 160, 120)      # patch L 118 on a ring of 138
check("a ball BRIGHTER than its ring still passes",
      REAL_CONTRAST(probe_img(bright, 140.0, 118.0), bright, bright.w(), bright.h()),
      "dl = +22 vs WHITE_CONTRAST_MIN %.1f" % F["WHITE_CONTRAST_MIN"])
check("a patch DARKER than its ring is now REJECTED by the bright pass",
      not REAL_CONTRAST(probe_img(darker, 118.0, 138.0), darker, darker.w(), darker.h()),
      "dl = -20: the old abs(dl) accepted this, dark_side_ok owns it now")
print()

npass = sum(1 for _, ok, _ in results if ok)
print("=" * 62)
print("RESULT: %d/%d checks PASS" % (npass, len(results)))
sys.exit(0 if npass == len(results) else 1)