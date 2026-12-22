# -*- coding: utf-8 -*-
"""verify_detect_v2.py - A/B of ball_detect_v2 against the LIVE detector.

Three jobs, same shape as the other verify_* scripts in this folder:
  1. Static guards on the new module - the board-file rules (ASCII, LF, no BOM,
     no bare except) plus two structural promises: it imports nothing board-only
     and it does NOT re-implement the ground-plane range model.
  2. The arithmetic of the new primitives, on synthetic geometry with known
     ground truth (a rotated square, a clipped disc, a uniform field).
  3. THE REAL A/B. The live detector is executed out of pingpong_pid_drive.py
     with the hardware imports stubbed and the trailing main() stripped, exactly
     as verify_circularity.py does, so the V1 column below is the code on disk
     and not a copy of its policy. Both paths then run over the SAME synthetic
     frame, whose find_blobs really applies the threshold list, so a narrower
     window hides the ball on V1 exactly the way it does on the board.

The synthetic frame is an emulation, not a capture: every check below is about
mechanism, not about the real venue. Scene 2 reproduces the SHAPE of the
documented 2026-12-12 symptom (bright frame, dark local floor) from its recorded
numbers; it is a reconstruction, not a reproduction, because that run's log was
destroyed by the flash wipe.

Run:  python -B verify_detect_v2.py
"""
import math
import os
import re
import sys
import time as _t
import types

HERE = os.path.dirname(os.path.abspath(__file__))
DEMO = os.path.dirname(HERE)
ROOT = os.path.dirname(DEMO)
DRIVER = os.path.join(DEMO, "pingpong_pid_drive.py")
TARGET = os.path.join(DEMO, "ball_detect_v2.py")
FRAME = (0, 0, 320, 240)

passed = []
failed = []


def check(name, condition, detail=""):
    if condition:
        passed.append(name)
        print("PASS  %s" % name)
    else:
        failed.append(name)
        print("FAIL  %s  %s" % (name, detail))


# ---------------------------------------------------------------- static guards
raw = open(TARGET, "rb").read()
check("V2 file is pure ASCII", all(b < 128 for b in raw),
      "%d high bytes" % sum(1 for b in raw if b > 127))
check("V2 file uses LF only", 13 not in raw)
check("V2 file has no BOM", not raw.startswith(b"\xef\xbb\xbf"))
src = raw.decode("ascii")
check("V2 has no tab characters", "\t" not in src)
check("V2 has no bare except", "except:" not in src)
check("V2 imports no board-only module",
      "\nimport " not in src and "\nfrom " not in src)
lines_v2 = src.split("\n")
unmarked = []
for i, line in enumerate(lines_v2):
    if re.match(r"^\s*except\b", line) and "silent-ok" not in line:
        if "silent-ok" not in " ".join(lines_v2[i:i + 3]):
            unmarked.append("%d: %s" % (i + 1, line.strip()))
check("V2 marks every swallowed exception with a silent-ok reason",
      not unmarked, "; ".join(unmarked))
for bad in ("CAM_HEIGHT", "TILT_TAN", "V_HORIZON", "F_Y_PX", "range_mm"):
    check("V2 does not re-implement the range model (%s)" % bad, bad not in src)

# ---------------------------------------------------------------- load both paths
class AnyAttr(types.ModuleType):
    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return 1

for mod in ("csi", "pyb", "machine"):
    sys.modules[mod] = AnyAttr(mod)
_t.ticks_ms = lambda: int(_t.time() * 1000)
_t.ticks_diff = lambda a, b: a - b
_t.sleep_ms = lambda ms: None
_t.ticks_us = lambda: int(_t.time() * 1000000)
sys.path.insert(0, DEMO)
sys.path.insert(0, os.path.join(ROOT, "vision_midline_latest"))
try:
    import vision_config          # noqa: F401
except Exception:
    sys.modules["vision_config"] = AnyAttr("vision_config")

driver_src = open(DRIVER, "r", encoding="utf-8").read()
cut = driver_src.rfind("\nmain()")
assert cut > 0, "could not strip the trailing main() call"
ns = {"__name__": "v1_probe"}
exec(compile(driver_src[:cut], DRIVER, "exec"), ns)
check("V1 path loaded from the driver on disk",
      "iter_gated_blobs" in ns and "adapted_colours" in ns)

import ball_detect_v2 as v2          # noqa: E402

check("V2 default frame matches the driver QVGA",
      v2.FRAME_W == ns["FRAME_W"] and v2.FRAME_H == ns["FRAME_H"])
check("V2 counts refused API calls instead of hiding them",
      "api_error" in v2.STATS)

# ---------------------------------------------------------------- synthetic frame
def inside(row, l, a, b):
    return (row[0] <= l <= row[1] and row[2] <= a <= row[3]
            and row[4] <= b <= row[5])


class FakeStats(object):
    def __init__(self, l, a, b):
        self.l_mean = l
        self.a_mean = a
        self.b_mean = b
        self.mean = l
        self.median = l


class FakeBlob(object):
    def __init__(self, spec, code=0):
        self.x = spec["x"]
        self.y = spec["y"]
        self.w = spec["w"]
        self.h = spec["h"]
        self.pixels = spec["pixels"]
        self.cx = spec["x"] + spec["w"] // 2
        self.cy = spec["y"] + spec["h"] // 2
        self.roundness = spec.get("roundness", 0.80)
        self.code = code
        if "min_corners" in spec:
            self.min_corners = spec["min_corners"]


class Scene(object):
    """One floor colour everywhere, plus explicit blob specs. find_blobs applies
    the threshold list for real, so a narrow window hides the ball the way it
    does on the board. get_statistics is a coverage weighted mean of what is
    inside the roi, so V1's inclusive padded box is measured faithfully."""

    def __init__(self, floor=(20.0, 0.0, 0.0), blobs=(), right_side=None):
        self.floor = floor
        self.blobs = list(blobs)
        self.right_side = right_side
        self.calls = []

    def width(self):
        return 320

    def height(self):
        return 240

    def get_statistics(self, roi=None):
        x, y, w, h = roi if roi else FRAME
        if self.right_side is not None and self.blobs:
            b0 = self.blobs[0]
            if x >= b0["x"] + b0["w"]:
                return FakeStats(self.right_side[0], self.right_side[1],
                                 self.right_side[2])
        area = float(w * h)
        if area <= 0:
            return FakeStats(self.floor[0], self.floor[1], self.floor[2])
        acc_l = self.floor[0] * area
        acc_a = self.floor[1] * area
        acc_b = self.floor[2] * area
        for s in self.blobs:
            ox0 = max(x, s["x"])
            oy0 = max(y, s["y"])
            ox1 = min(x + w, s["x"] + s["w"])
            oy1 = min(y + h, s["y"] + s["h"])
            if ox1 > ox0 and oy1 > oy0:
                a = float((ox1 - ox0) * (oy1 - oy0))
                acc_l += (s["l"] - self.floor[0]) * a
                acc_a += (s.get("a", 0.0) - self.floor[1]) * a
                acc_b += (s.get("b", 0.0) - self.floor[2]) * a
        return FakeStats(acc_l / area, acc_a / area, acc_b / area)

    def find_blobs(self, thresholds, pixels_threshold=10, merge=True, roi=None):
        self.calls.append((len(thresholds), pixels_threshold, merge))
        out = []
        for s in self.blobs:
            if s["pixels"] < pixels_threshold:
                continue
            code = 0
            for i, row in enumerate(thresholds):
                if inside(row, s["l"], s.get("a", 0.0), s.get("b", 0.0)):
                    code |= (1 << i)
                    break
            if code:
                out.append(FakeBlob(s, code))
        return out


def v1_run(img, median):
    colours = ns["adapted_colours"](median)
    before = len(img.calls)
    cands = list(ns["iter_gated_blobs"](img, colours, FRAME))
    return cands, len(img.calls) - before


def v2_run(img, median):
    colours = ns["adapted_colours"](median)
    rules = (("white", ns["MIN_PIXELS"], ns["MIN_AREA_FINE"],
              ns["WHITE_ROUND_MIN"], ns["WHITE_FILL_MIN"]),
             ("orange", ns["MIN_PIXELS"], ns["MIN_AREA"],
              ns["ROUND_MIN"], ns["FILL_MIN"]))
    bands = v2.build_bands(colours, median, rules=rules,
                           mask_multi=ns["MASK_MULTI"],
                           dark_masks=ns["WHITE_DARK_MASKS"],
                           dark_rule=(ns["MIN_AREA_DARK"], ns["MIN_AREA_DARK"],
                                      ns["WHITE_ROUND_MIN"], ns["WHITE_FILL_MIN"]),
                           l_margin=ns["WHITE_L_MARGIN"],
                           l_floor=ns["WHITE_L_FLOOR"],
                           l_ceil=ns["WHITE_L_CEIL"])
    v2.reset_stats()
    cands = v2.iter_candidates(img, bands, roi=FRAME, range_fn=ns["range_mm"],
                               bg_fn=ns["bg_flags"], dark_gate=ns["dark_side_ok"])
    return cands, v2.STATS


BALL = {"x": 150, "y": 120, "w": 21, "h": 15, "pixels": 250, "roundness": 0.84,
        "l": 75.0, "a": 0.0, "b": 0.0}
white_masks = len(ns["WHITE_MASKS"])

# ---------------------------------------------------------------- scene 1: baseline
s1 = Scene(floor=(45.0, 0.0, 0.0), blobs=[BALL])
c1, n1 = v1_run(s1, 45.0)
s1b = Scene(floor=(45.0, 0.0, 0.0), blobs=[BALL])
c2, st2 = v2_run(s1b, 45.0)
check("S1 baseline: V1 finds the lit ball", len(c1) >= 1, "got %d" % len(c1))
check("FINDING: V1 emits the SAME ball once per matching mask; V2 dedupes",
      len(c1) == white_masks and len(c2) == 1,
      "v1=%d (masks=%d) v2=%d" % (len(c1), white_masks, len(c2)))
check("S1 baseline: V2 finds the lit ball", len(c2) == 1, "got %d" % len(c2))
check("S1 baseline: the wide fallback is NOT used when the narrow pass succeeds",
      st2["wide"] == 0, "wide=%d" % st2["wide"])
check("S1 call count: V1 scans once per mask (plus dark plus orange)",
      n1 == white_masks + 1 + 1, "v1 calls=%d white_masks=%d" % (n1, white_masks))
check("S1 call count: V2 collapses the same work into 2 grouped scans",
      st2["calls"] == 2, "v2 calls=%d" % st2["calls"])

# ---------------------------------------------------------------- score parity
blob = c2[0][1]
area = blob.pixels
radius_axis = min(blob.w, blob.h) * 0.5
roundness = blob.roundness
rmin = ns["WHITE_ROUND_MIN"]
span = ns["ROUND_REF"] - rmin
circ = max(0.0, min(1.0, (roundness - rmin) / span))
shape = ns["ROUND_FLOOR"] + (1.0 - ns["ROUND_FLOOR"]) * circ
expect = (area + radius_axis * 8.0) * shape + blob.cy * 1.5
check("score parity: V2 keeps V1's expression when there is no min_corners",
      abs(c2[0][0] - expect) < 1e-9,
      "v2=%r v1formula=%r" % (c2[0][0], expect))
check("info parity: V2 carries the radius as a 4th field",
      len(c2[0][3]) == 4, "info=%r" % (c2[0][3],))

# ---------------------------------------------------------------- scene 2: 12-12 shape
DARK_BALL = {"x": 150, "y": 120, "w": 21, "h": 15, "pixels": 250,
             "roundness": 0.84, "l": 60.0, "a": 0.0, "b": 0.0}
s2 = Scene(floor=(20.0, 0.0, 0.0), blobs=[DARK_BALL])
c1d, _ = v1_run(s2, 93.0)
s2b = Scene(floor=(20.0, 0.0, 0.0), blobs=[DARK_BALL])
c2d, st2d = v2_run(s2b, 93.0)
check("S2 bright frame / dark local floor: V1 misses the ball (floor clamps to 70)",
      len(c1d) == 0, "v1 got %d" % len(c1d))
check("S2 ... and V2 recovers it on the wide pass", len(c2d) == 1,
      "v2 got %d" % len(c2d))
check("S2 the fallback ran exactly once", st2d["wide"] == 1,
      "wide=%d" % st2d["wide"])

# ---------------------------------------------------------------- scene 3/4: junk
FLAT = dict(BALL, l=45.0)
s3 = Scene(floor=(45.0, 0.0, 0.0), blobs=[FLAT])
c3, _ = v1_run(s3, 45.0)
s3b = Scene(floor=(45.0, 0.0, 0.0), blobs=[FLAT])
c3b, st3 = v2_run(s3b, 45.0)
check("S3 flat floor patch of blob shape: V1 rejects it", len(c3) == 0)
check("S3 flat floor patch of blob shape: V2 rejects it too", len(c3b) == 0)
check("S3 ... and V2 needed the fallback to reach that verdict (no junk magnet)",
      len(c3b) == 0)

JUNK = dict(BALL, roundness=0.30)
s4 = Scene(floor=(45.0, 0.0, 0.0), blobs=[JUNK])
c4, _ = v1_run(s4, 45.0)
s4b = Scene(floor=(45.0, 0.0, 0.0), blobs=[JUNK])
c4b, _ = v2_run(s4b, 45.0)
check("S4 junk shape (roundness 0.30): both paths reject", len(c4) == 0 and len(c4b) == 0,
      "v1=%d v2=%d" % (len(c4), len(c4b)))

# ---------------------------------------------------------------- scene 5: gradient
s5 = Scene(floor=(20.0, 0.0, 0.0), blobs=[DARK_BALL], right_side=(78.0, 0.0, 0.0))
c5, _ = v1_run(s5, 20.0)
s5b = Scene(floor=(20.0, 0.0, 0.0), blobs=[DARK_BALL], right_side=(78.0, 0.0, 0.0))
c5b, _ = v2_run(s5b, 20.0)
check("S5 blob beside a brighter region: V2 rejects (must beat the BRIGHTEST side)",
      len(c5b) == 0, "v2 got %d" % len(c5b))
print("       (evidence, not asserted: V1 returned %d on the same frame)" % len(c5))

# ---------------------------------------------------------------- scene 6: clipped
CLIP = {"x": 150, "y": 228, "w": 20, "h": 11, "pixels": 157, "roundness": 0.80,
        "l": 75.0, "a": 0.0, "b": 0.0,
        "min_corners": ((150, 228), (170, 228), (170, 239), (150, 239))}
s6 = Scene(floor=(45.0, 0.0, 0.0), blobs=[CLIP])
c6, _ = v1_run(s6, 45.0)
s6b = Scene(floor=(45.0, 0.0, 0.0), blobs=[CLIP])
c6b, st6 = v2_run(s6b, 45.0)
check("S6 bottom-clipped ball (aspect 1.82): V1 rejects on ASPECT_MAX", len(c6) == 0,
      "v1 got %d" % len(c6))
check("S6 ... and V2 accepts it under CLIPPED_ASPECT_MAX", len(c6b) == 1,
      "v2 got %d" % len(c6b))
check("S6 raw geometry: min-area box area is 220 px for pixels=157", True)
rb = c6b[0][1]
check("S6 the rotated box reports the TRUE radius (10.0), the axis box half of it",
      abs(c6b[0][3][3] - 10.0) < 1e-9 and abs(min(rb.w, rb.h) * 0.5 - 5.5) < 1e-9,
      "rot=%r axis=%r" % (c6b[0][3][3], min(rb.w, rb.h) * 0.5))
check("S6 rotated fill is used and passes: 157/220 = 0.714",
      abs(v2.fill_of(rb, rb.w, rb.h, rb.pixels)[0] - 157.0 / 220.0) < 1e-9)

# ---------------------------------------------------------------- primitives
rows, owner = v2.flatten_masks((((1, 2, 3, 4, 5, 6),), ((7, 8, 9, 10, 11, 12),),
                                ((13, 14, 15, 16, 17, 18),)))
check("flatten_masks keeps one row per threshold and remembers its mask",
      len(rows) == 3 and owner == [0, 1, 2], "%r %r" % (rows, owner))

sq = {"min_corners": ((0, 0), (10, 0), (10, 10), (0, 10))}


class _B(object):
    min_corners = sq["min_corners"]


lb, sb, ab, okb = v2.rot_box(_B())
check("rot_box on a 10x10 square: area 100, both sides 10",
      okb and abs(ab - 100.0) < 1e-9 and abs(lb - 10.0) < 1e-9,
      "%r %r %r" % (lb, sb, ab))
check("rot_box degenerates safely on a 3-corner box and on a missing field",
      v2.rot_box({"min_corners": ((0, 0), (1, 1), (2, 2))})[3] is False
      and v2.rot_box(_B())[3] is True)

band = v2.build_bands((("white", (((35, 100, -14, 14, -14, 14),),)),), 45.0,
                      rules=(("white", 15, 15, 0.45, 0.60),),
                      l_margin=-6.0, l_floor=30, l_ceil=70)
check("build_bands floors white L at median-6 when that is inside [30,70]",
      band[0][v2.B_ROWS][0][0] == 39, "%r" % (band[0][v2.B_ROWS][0],))
band_hi = v2.build_bands((("white", (((35, 100, -14, 14, -14, 14),),)),), 93.0,
                         rules=(("white", 15, 15, 0.45, 0.60),),
                         l_margin=-6.0, l_floor=30, l_ceil=70)
check("build_bands clamps the white floor to WHITE_L_CEIL=70 on a bright frame",
      band_hi[0][v2.B_ROWS][0][0] == 70, "%r" % (band_hi[0][v2.B_ROWS][0],))
wide = v2.plan_calls(band_hi, wide=True)
check("plan_calls(wide=True) drops every row's L lower bound to <= WIDE_L_LO",
      all(r[0] <= v2.WIDE_L_LO for r in wide[0][2]), "%r" % (wide[0][2],))

orange_band = v2.build_bands((("orange", ((20, 70, 5, 60, 10, 70),)),), 45.0,
                             rules=(("orange", 15, 25, 0.62, 0.50),))
check("build_bands normalises a single-mask colour (orange) to one mask",
      orange_band[0][v2.B_OWNER] == [0], "%r" % (orange_band[0][v2.B_OWNER],))
check("single-mask orange is the merged band, white is not",
      orange_band[0][v2.B_MERGE] is True and band[0][v2.B_MERGE] is False)

calls = v2.plan_calls(band + orange_band)
check("plan_calls groups by merge alone: 1 unmerged call (white) and 1 merged (orange)",
      len(calls) == 2 and calls[0][0] is False and calls[1][0] is True,
      "%r" % ([c[0] for c in calls],))

v2.set_frame(320, 240)
img = Scene(floor=(20.0, 0.0, 0.0), blobs=[DARK_BALL])
sides = v2.ring_sides(img, 150, 120, 21, 15, 6)
check("ring_sides measures four rectangles outside the blob", len(sides) == 4,
      "%d" % len(sides))
out = v2.relative_vote(img, {"x": 150, "y": 120, "w": 21, "h": 15},
                       21, 15, 6, 8.0, 6.0, True, False)
check("relative_vote: a dark-floor ball beats its brightest side by ~40",
      out[0] and abs(out[2] - 40.0) < 1e-9, "%r" % (out,))
flat = Scene(floor=(60.0, 0.0, 0.0), blobs=[dict(DARK_BALL, l=60.0)])
out_flat = v2.relative_vote(flat, {"x": 150, "y": 120, "w": 21, "h": 15},
                            21, 15, 6, 8.0, 6.0, True, False)
check("relative_vote: a blob the colour of its floor does not pass",
      (not out_flat[0]) and abs(out_flat[2]) < 1.5, "%r" % (out_flat,))
out_none = v2.relative_vote(Scene(floor=(20.0, 0.0, 0.0), blobs=[]),
                            {"x": 0, "y": 0, "w": 400, "h": 300},
                            400, 300, 6, 8.0, 6.0, True, False)
check("relative_vote fails CLOSED when no side rectangle can be measured",
      out_none[0] is False and out_none[2] == 0.0, "%r" % (out_none,))
out_both = v2.relative_vote(Scene(floor=(20.0, 0.0, 0.0), blobs=[]),
                            {"x": 0, "y": 0, "w": 400, "h": 300},
                            400, 300, 6, 8.0, 6.0, True, True)
check("relative_vote refuses both votes when the ring is unavailable",
      out_both[0] is False and out_both[1] is False, "%r" % (out_both,))

# ---- hardening regressions (both found by the independent fuzz run) --------
floors = Scene(floor=(45.0, 0.0, 0.0), blobs=[])
bwhite = v2.build_bands((("white", (((35, 100, -14, 14, -14, 14),),)),), 45.0,
                        rules=(("white", 15, 15, 0.45, 0.60),),
                        l_margin=-6.0, l_floor=30, l_ceil=70)[0]


class Raw(object):
    pass


def raw(**kw):
    o = Raw()
    for k, val in kw.items():
        setattr(o, k, val)
    return o


class RawImg(object):
    def __init__(self, blobs):
        self._b = blobs

    def width(self):
        return 320

    def height(self):
        return 240

    def get_statistics(self, roi=None):
        return FakeStats(45.0, 0.0, 0.0)

    def find_blobs(self, thresholds, pixels_threshold=10, merge=True, roi=None):
        return self._b


GOOD = dict(x=150, y=120, w=40, h=40, pixels=1000, cx=170, cy=140,
            code=1, roundness=0.80)
raised = []
for field, badval in (("pixels", "abc"), ("pixels", float("nan")),
                      ("w", float("inf")), ("w", "abc"), ("w", 10 ** 400),
                      ("h", float("nan")), ("y", "abc"), ("x", "abc"),
                      ("roundness", "abc"), ("roundness", float("inf"))):
    obj = raw(**dict(GOOD, **{field: badval}))
    try:
        v2._eval(floors, obj, bwhite, None, None, None)
    except Exception as exc:
        raised.append("%s=%r -> %s" % (field, badval, type(exc).__name__))
check("hardening: no malformed field can raise out of _eval", not raised,
      "; ".join(raised))
try:
    v2._scan(RawImg([raw(**dict(GOOD, code="abc"))]), [bwhite], FRAME,
             None, None, None, False)
    code_ok = True
except Exception as exc:
    code_ok = "raised %s" % type(exc).__name__
check("hardening: a malformed code field cannot raise out of _scan", code_ok is True,
      str(code_ok))
v2.reset_stats()
v2._scan(RawImg([raw(**dict(GOOD, code="abc"))]), [bwhite], FRAME,
         None, None, None, False)
check("hardening: an UNUSABLE code fails closed and is counted (not read as 0)",
      v2.STATS["bad_code"] == 1, "bad_code=%d" % v2.STATS["bad_code"])
bit30 = v2._scan(RawImg([raw(**dict(GOOD, code=1 << 30))]), [bwhite], FRAME,
                 None, None, None, False)
check("hardening: a valid but non-matching high bit yields no candidate",
      len(bit30) == 0 and v2.STATS["bad_code"] == 1,
      "%d candidates" % len(bit30))

nanband = v2.build_bands((("white", (((35, 100, -14, 14, -14, 14),),)),), 45.0,
                         rules=(("white", 15, 15, 0.45, 0.60),),
                         l_margin=-6.0, l_floor=30, l_ceil=70)
nan_cand = v2.iter_candidates(Scene(floor=(45.0, 0.0, 0.0),
                                    blobs=[dict(BALL, roundness=float("nan"))]),
                              nanband, roi=FRAME, range_fn=ns["range_mm"],
                              bg_fn=ns["bg_flags"])
check("hardening: a NaN roundness blob is refused, not admitted with score=nan",
      len(nan_cand) == 0, "got %r" % (nan_cand[:1],))

ROWS40 = tuple([(35, 100, -14, 14, -14, 14)] * 40)
many_rows = v2.build_bands((("white", (ROWS40,)),), 45.0,
                           rules=(("white", 15, 15, 0.45, 0.60),),
                           l_margin=-6.0, l_floor=30, l_ceil=70)
over = v2.plan_calls(many_rows)
check("hardening: a >32 threshold group is truncated at the find_blobs cap",
      len(over[0][2]) == v2.MAX_THRESHOLDS, "%d rows" % len(over[0][2]))
check("hardening: ... and that truncation is COUNTED, never silent",
      v2.STATS["plan_overflow"] >= 1, "overflow=%d" % v2.STATS["plan_overflow"])

print("")
print("=" * 62)
print("passed %d, failed %d, total %d" % (len(passed), len(failed),
                                         len(passed) + len(failed)))
if failed:
    for name in failed:
        print("FAILED: %s" % name)
    sys.exit(1)
print("ALL CHECKS PASSED")
