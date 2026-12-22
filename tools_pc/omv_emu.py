"""omv_emu.py - offline OpenMV emulation for pingpong_pid_drive.py.

WHY THIS EXISTS
    find_blobs() only exists on the camera. To score the driver's gates and
    selection against REAL captures we need the same image surface on the PC:
    LAB conversion, the same threshold masks, 8-connected components with the
    same area / roundness / fill / aspect / local-contrast measurements.

REUSE, NOT A SECOND SIMULATOR
    The project already ships a detector simulator at
    01_代码/vision_midline_latest/pc/sim/ (lab.py + image.py, used by
    verify_ballv3.py). This file imports THAT simulator (Ops.find_blobs,
    Blob, rgb_to_lab, in_thresholds) and only adds the thin adapter the driver
    needs: a csi.CSI stub whose snapshot() returns an object exposing
    find_blobs() / get_statistics() / draw_*() exactly as the V5 firmware does.

    Fidelity notes (each is a deliberate decision):
      * draw_*() arguments MUST be tuples, as on the firmware; a non-tuple
        raises TypeError. That is what made the 2026-12-01 red/green overlay
        vanish, so the emulator must be able to reproduce it.
      * Blob fields are ATTRIBUTES (blob.pixels is an int, never a method).
      * find_blobs(merge=False) is honoured (white needs it; merging fused the
        ball into the bright patch, see the driver header).
      * get_statistics() returns l_mean/a_mean/b_mean/l_median/l_stdev, both
        for the whole frame and for an roi=(x, y, w, h) tuple.
      * The emulator does NOT model the camera's integer LAB approximation,
        RGB565 quantisation or JPEG artefacts. Absolute thresholds read
        offline are therefore indicative, not board-exact; a constant that
        came from these images is labelled OFFLINE-MEASURED in the report.

Pure ASCII, no side effects, no randomness.
"""

import os
import sys

import numpy as np
from PIL import Image

_HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(_HERE, "..", "..", ".."))
SIM_DIR = os.path.join(ROOT, "01_代码", "vision_midline_latest", "pc", "sim")
CFG_DIR = os.path.join(ROOT, "01_代码", "vision_midline_latest")
if SIM_DIR not in sys.path:
    sys.path.insert(0, SIM_DIR)

from image import Ops, SimImage, Blob, _clip_roi        # noqa: E402
from lab import rgb_to_lab, in_thresholds               # noqa: E402


# ---------------------------------------------------------------------------
# FIRMWARE BLOB SHAPE (2026-12-06, after a real field crash)
#
# The board's find_blobs() does NOT return this simulator's Blob. Measured on
# the real camera after an untethered run died with
#     TypeError: can't convert tuple to int
#   main.py run, then main, then weak_run, then iter_gated_blobs
# at the line that does int(val(b, 'w', 0)), on frames 1..3, with LOCKED=0 and
# zero motion commands:
#   1. type(b) prints the class named tuple, yet isinstance(b, tuple) is False;
#   2. len(b) == 23, positional fields x, y, w, h, cx, cy, pixels, rotation,
#      code, count, perimeter, roundness, ...;
#   3. w / h / pixels / cx / cy / roundness are int ATTRIBUTES;
#   4. callable(b.w) is False and b.w() raises TypeError about an int not
#      being callable (CPython words it 'is not callable'; MicroPython words
#      it 'isn't callable'. The wording cannot be reproduced here, the
#      failure can);
#   5. a FLAT 6-tuple threshold, (33, 56, -14, 14, -14, 14), raises
#      TypeError("object 'int' isn't a tuple or list") while a single wrapped
#      row, a multi-row tuple and list[(...)] all work.
# The old emulator modelled (3) only, so int(val(b, ...)) could never see a
# non-scalar and this whole crash class stayed invisible offline.
#
# FIRMWARE_BLOB_SHAPE makes find_blobs() hand back objects that reproduce (1),
# (2) and (4) as well; the argument check in EmuImage.find_blobs reproduces
# (5). Every named attribute is delegated to the underlying simulator Blob, so
# the existing harness keeps reading blob.w / blob.pixels / blob.rect as before.
FIRMWARE_BLOB_SHAPE = True

# Exactly 23 fields, as len() reports on the board. The names up to roundness
# are the ones the crash report and tooling actually showed; the rest are the
# firmware's remaining positional slots, never read by the driver by name or
# by index, so their identities affect no gate.
FIRMWARE_BLOB_FIELDS = (
    "x", "y", "w", "h", "cx", "cy", "pixels", "rotation", "code", "count",
    "perimeter", "roundness", "compactness", "density", "area", "min_x",
    "min_y", "max_x", "max_y", "rect", "corners", "seed", "id",
)


def _make_firmware_blob_class():
    # Build the blob class whose NAME is tuple. The board prints a class named
    # tuple for a blob while isinstance(b, tuple) is False, i.e. MicroPython's
    # class carries the name but is not the builtin. Renaming the class and
    # pointing __module__ at builtins reproduces that observable behaviour
    # (str(type(b)) omits a builtins module prefix) and isinstance against the
    # real tuple stays False.
    class _FirmwareBlob(object):
        def __init__(self, src):
            self._src = src
            self._vals = tuple(getattr(src, f, 0) for f in FIRMWARE_BLOB_FIELDS)

        def __len__(self):
            return len(FIRMWARE_BLOB_FIELDS)

        def __getitem__(self, i):
            return self._vals[i]

        def __iter__(self):
            return iter(self._vals)

        def __repr__(self):
            return 'tuple(%s)' % ', '.join(repr(v) for v in self._vals)

        def __getattr__(self, name):
            # Named fields behave as on the board: real attributes where the
            # firmware exposes them, AttributeError where it does not (the
            # driver's val() turns that into its own default).
            return getattr(self._src, name)

    _FirmwareBlob.__name__ = 'tuple'
    _FirmwareBlob.__qualname__ = 'tuple'
    _FirmwareBlob.__module__ = 'builtins'
    return _FirmwareBlob


FirmwareBlob = _make_firmware_blob_class()


def firmware_blob(src):
    # Wrap a simulator Blob in the firmware's blob shape.
    return FirmwareBlob(src)


def check_thresholds_shape(thresholds):
    # Reproduce the firmware's threshold-argument validation (point 5). A flat
    # 6-tuple is rejected; a single wrapped row, several rows and list[(...)]
    # are accepted. Raising the SAME TypeError as the board is the point: the
    # driver wraps find_blobs in a try, so a wrong mask shape must fail exactly
    # here, offline, instead of silently detecting nothing.
    try:
        rows = list(thresholds)
    except TypeError:
        raise TypeError("object '%s' isn't a tuple or list"
                        % type(thresholds).__name__)
    for row in rows:
        if not isinstance(row, (tuple, list)):
            raise TypeError("object '%s' isn't a tuple or list"
                            % type(row).__name__)
        if len(row) < 6:
            raise TypeError('threshold row wants 6 values, got %d' % len(row))
    return True

__all__ = ["EmuImage", "CSI", "Done", "load_frame", "RGB565", "QVGA", "VGA",
           "FirmwareBlob", "firmware_blob", "check_thresholds_shape",
           "FIRMWARE_BLOB_SHAPE", "FIRMWARE_BLOB_FIELDS",
           "ground_range_qvga", "ground_range_qvga_paraxial", "row_of_range_qvga",
           "range_residuals", "CALIB_TABLE_QVGA", "CAL_ROWS_QVGA"]

# ---------------------------------------------------------------------------
# QVGA ground-plane range model, shared by the harness and by the driver.
#
# Source: README section 8, the 2026-11-23 ten-point sweep on THIS car
#   CAM_HEIGHT_MM  346.0   lens centre -> floor (tape, car on its wheels)
#   BALL_RADIUS_MM  20.0   official ball
#   F_Y_PX         590     VGA, = 2 * F_X_PX(295), pinned, not fitted
#   V_HORIZON_PX   189.6   VGA, fitted from the sweep
# Halving F_Y and the horizon and using cy in QVGA rows is EXACT, not an
# approximation: the ratio (cy_vga/2 - h/2) equals (cy_vga - h) / 2 times
# everything else scaled by 1/2, and both F and the denominator scale together.
#
# MOUNT CHANGED 2026-12-06 (user-confirmed): lens centre 500 mm above the
# ground, tilted DOWN 19.86 deg. Three tape points: ball centre 1.20 m at QVGA
# row 129.8, 1.60 m at row 104.0, 2.00 m at row 87.0; rms 0.21 px. The old 346 mm / V_HORIZON 189.6 numbers and the
# README section 8 sweep that fitted them belong to the previous bracket and are
# SUPERSEDED; no residual can be scored against them any more. vision_config.py
# now carries the same 500 mm / 12 deg numbers and (since 2026-12-06) the same
# exact projection, so the harness, the driver and cfg finally agree.
# ---------------------------------------------------------------------------
RANGE_CAM_HEIGHT_MM = 500.0
RANGE_BALL_RADIUS_MM = 20.0
RANGE_F_Y_QVGA = 295.0
RANGE_TILT_TAN = 0.3612055           # tan(19.86 deg), 2026-12-06 three-point fit
RANGE_V_CENTRE_QVGA = 120.0
RANGE_V_HORIZON_QVGA = 13.44         # = 120 - 295 * tan(19.86 deg)

# Rows the model table is printed for (MODEL rows, not measurements).
CAL_ROWS_QVGA = (64, 73, 87, 104, 109, 130, 150, 178, 197, 220, 239)

# SUPERSEDED 2026-12-06: (true distance mm, measured VGA cy, predicted VGA cy)
# from README section 8, taken with the 346 mm / 4.88 deg bracket. Kept only as
# a record; nothing scores against it any more.
CALIB_TABLE_QVGA_SUPERSEDED = (
    (1200.0, 352.0, None),
    (1200.0, 349.0, 352.4),
    (1300.0, 337.0, 339.5),
    (1400.0, 327.0, 328.5),
    (1500.0, 319.8, None),
    (1600.0, 309.1, 310.5),
    (1700.0, 302.5, 303.1),
    (1800.0, 296.1, 296.6),
    (1900.0, 290.0, 290.7),
    (2000.0, 285.0, 287.6),
)
CALIB_TABLE_QVGA = CALIB_TABLE_QVGA_SUPERSEDED


def ground_range_qvga(cy):
    """Ball-centre distance in mm from a QVGA ball-centre row (cy).

    EXACT tilted-plane projection, identical to the driver's range_mm() and to
    vision_config.row_to_range_mm() (2026-12-06)."""
    h = RANGE_CAM_HEIGHT_MM - RANGE_BALL_RADIUS_MM
    u = float(cy) - RANGE_V_CENTRE_QVGA
    num = h * (RANGE_F_Y_QVGA - u * RANGE_TILT_TAN)
    den = u + RANGE_F_Y_QVGA * RANGE_TILT_TAN
    if num <= 0.0 or den <= 0.5:
        return -1.0
    return num / den


def ground_range_qvga_paraxial(cy):
    """The 2026-11-23 paraxial form, kept as the comparison column."""
    h = RANGE_CAM_HEIGHT_MM - RANGE_BALL_RADIUS_MM
    den = float(cy) - RANGE_V_HORIZON_QVGA
    if den <= 0.5:
        return -1.0
    return h * RANGE_F_Y_QVGA / den


def row_of_range_qvga(d_mm):
    """Inverse of ground_range_qvga: the QVGA row a ball at d_mm must show."""
    if d_mm <= 0.0:
        return -1.0
    h = RANGE_CAM_HEIGHT_MM - RANGE_BALL_RADIUS_MM
    return RANGE_V_CENTRE_QVGA + RANGE_F_Y_QVGA * (h - d_mm * RANGE_TILT_TAN) \
        / (d_mm + h * RANGE_TILT_TAN)


def range_residuals():
    """[(cy_qvga, d_exact, d_paraxial, diff_pct)] for the start-up row table.

    The name is kept so existing callers do not break, but there is no residual
    any more: the only sweep this project has was taken on the previous bracket
    and is superseded (see CALIB_TABLE_QVGA_SUPERSEDED). What is printed now is
    the model against its own paraxial predecessor, which is exactly the
    difference a reader has to judge.
    """
    out = []
    for cy in CAL_ROWS_QVGA:
        d_ex = ground_range_qvga(cy)
        d_px = ground_range_qvga_paraxial(cy)
        diff = 0.0 if d_ex <= 0.0 else 100.0 * (d_px - d_ex) / d_ex
        out.append((cy, d_ex, d_px, diff))
    return out

# csi() constants. The numeric values are irrelevant offline; only the names
# the driver uses are.
RGB565 = 0
GRAYSCALE = 1
QVGA = 2
VGA = 3

FRAME_QVGA = (320, 240)


class Done(Exception):
    """Raised by CSI.snapshot() when the queued real frames are exhausted.

    weak_run() is an infinite loop, so an offline run needs a deterministic
    stop. Raising from snapshot() stops it exactly at the end of the frame
    sequence, with no wall-clock timing involved.
    """


class FakeStats(object):
    """The subset of OpenMV image statistics the driver reads."""

    __slots__ = ("l_mean", "a_mean", "b_mean", "l_median", "l_stdev",
                 "a_stdev", "b_stdev")

    def __init__(self, l_mean, a_mean, b_mean, l_median, l_stdev,
                 a_stdev=0.0, b_stdev=0.0):
        self.l_mean = int(round(l_mean))
        self.a_mean = int(round(a_mean))
        self.b_mean = int(round(b_mean))
        self.l_median = int(round(l_median))
        self.l_stdev = float(l_stdev)
        self.a_stdev = float(a_stdev)
        self.b_stdev = float(b_stdev)

    def stdev(self):
        return (self.l_stdev, self.a_stdev, self.b_stdev)


def _lab_cache(rgb):
    return rgb_to_lab(rgb).astype(np.float64)


def _stats_from_lab(lab):
    L = lab[..., 0]
    A = lab[..., 1]
    B = lab[..., 2]
    return FakeStats(float(L.mean()), float(A.mean()), float(B.mean()),
                     float(np.median(L)), float(L.std()),
                     float(A.std()), float(B.std()))


class EmuImage(object):
    """One emulated OpenMV image frame. Mirrors the firmware surface exactly:

        find_blobs(thresholds, pixels_threshold=, merge=)   -> list[Blob]
        get_statistics() / get_statistics(roi=(x, y, w, h)) -> FakeStats
        draw_rectangle(rect, color=, thickness=)
        draw_circle((x, y, r), color=, thickness=)
        draw_string((x, y), text, color=, scale=, mono_space=)
        draw_line((x1, y1, x2, y2), color=)
        .width / .height
    """

    def __init__(self, sim, draws=None, frame_id=0):
        self._sim = sim
        self._ops = Ops(None)
        self.width = int(sim.width)
        self.height = int(sim.height)
        self.frame_id = int(frame_id)
        self.draws = [] if draws is None else draws
        self._lab = None

    # -- pixels ------------------------------------------------------------
    @property
    def rgb(self):
        return self._sim.rgb

    def _lab_of(self):
        if self._lab is None:
            self._lab = _lab_cache(self._sim.rgb)
        return self._lab

    # -- detection ---------------------------------------------------------
    def find_blobs(self, thresholds, pixels_threshold=4, merge=True, roi=None):
        # Blobs come back in FRAME coordinates from the shared simulator, in the
        # firmware's own object shape (see FIRMWARE_BLOB_SHAPE above). The
        # threshold shape is validated first, exactly as the board does.
        check_thresholds_shape(thresholds)
        blobs = self._ops.find_blobs(self._sim, thresholds,
                                     pixels_threshold=pixels_threshold,
                                     merge=merge, roi=roi)
        if FIRMWARE_BLOB_SHAPE:
            return [firmware_blob(b) for b in blobs]
        return blobs

    def get_statistics(self, roi=None):
        lab = self._lab_of()
        x, y, w, h = _clip_roi(roi, self.width, self.height)
        return _stats_from_lab(lab[y:y + h, x:x + w])

    # -- drawing (recorded, never fatal) -----------------------------------
    @staticmethod
    def _need_tuple(value, what):
        if not isinstance(value, (tuple, list)):
            raise TypeError("object '%s' isn't a tuple or list"
                            % type(value).__name__)
        return tuple(int(v) for v in value)

    def draw_rectangle(self, rect, color=(255, 255, 255), thickness=1):
        self.draws.append(("rect", self._need_tuple(rect, "rect"),
                           tuple(color), int(thickness)))

    def draw_circle(self, xy_r, color=(255, 255, 255), thickness=1):
        xy_r = self._need_tuple(xy_r, "xy_r")
        if len(xy_r) != 3:
            raise TypeError("draw_circle wants (x, y, r)")
        self.draws.append(("circle", xy_r, tuple(color), int(thickness)))

    def draw_string(self, xy, text, color=(255, 255, 255), scale=1,
                    mono_space=True):
        self.draws.append(("string", self._need_tuple(xy, "xy"),
                           str(text), tuple(color)))

    def draw_line(self, xy, color=(255, 255, 255), thickness=1):
        self.draws.append(("line", self._need_tuple(xy, "xy"),
                           tuple(color), int(thickness)))


class CSI(object):
    """The csi.CSI() camera stub.

    frames  : list of EmuImage (or paths / numpy arrays). snapshot() serves
              them in order and raises Done at the end.
    sim_fps : virtual milliseconds added to the fake clock per frame, so the
              driver's ms-based timers behave like a ~6 fps camera.
    """

    def __init__(self, frames=None, sim_fps_ms=160.0):
        self._frames = []
        self._i = 0
        self.sim_fps_ms = float(sim_fps_ms)
        self.exposure_us = None
        self.clock = None                 # set by the caller (FakeTime)
        if frames:
            self.set_frames(frames)

    def set_frames(self, frames):
        self._frames = []
        for f in frames:
            if isinstance(f, EmuImage):
                self._frames.append(f)
            elif isinstance(f, SimImage):
                self._frames.append(EmuImage(f))
            elif isinstance(f, np.ndarray):
                self._frames.append(EmuImage(SimImage(f)))
            else:
                self._frames.append(load_frame(f)[0])
        self._i = 0
        return self

    def reset(self):
        self._i = 0

    def pixformat(self, v):
        return v

    def framesize(self, v):
        return v

    def auto_gain(self, *a, **k):
        return None

    def auto_whitebal(self, *a, **k):
        return None

    def auto_exposure(self, flag, exposure_us=None):
        self.exposure_us = exposure_us

    def snapshot(self, time=None):
        if self._i >= len(self._frames):
            raise Done()
        img = self._frames[self._i]
        self._i += 1
        if self.clock is not None:
            self.clock.advance(self.sim_fps_ms)
        return img


def load_frame(path, size=FRAME_QVGA):
    """Load one real capture as (EmuImage, meta dict).

    VGA captures are scaled to QVGA with LANCZOS, which is what the sensor's
    own QVGA binning does to the field of view (same scene, half the pixels).
    """
    im = Image.open(path).convert("RGB")
    orig = im.size
    if size is not None and (im.size[0] != size[0] or im.size[1] != size[1]):
        im = im.resize(size, Image.LANCZOS)
    rgb = np.asarray(im, dtype=np.uint8)
    meta = {"path": path, "orig_size": orig, "size": im.size}
    return EmuImage(SimImage(rgb)), meta
