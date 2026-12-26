# Single-frame vision extracted from pingpong_pid_drive.py.
import time
import csi as S
import vision_config as cfg
WHITE_MASKS = tuple(getattr(cfg, "WHITE_THRESHOLDS_MULTI", (
    cfg.WHITE_THRESHOLDS,
    ((35, 100, -14, 14, -14, 14),),
    ((28, 78, -10, 10, -10, 10),),
)))
MASK_MULTI = ("white",)
COLOURS = (("white", WHITE_MASKS), ("orange", cfg.ORANGE_THRESHOLDS))
FRAME_W = 320
FRAME_H = 240
WHITE_L_MARGIN = -6            # L floor relative to the frame median
WHITE_L_FLOOR = 30
WHITE_L_CEIL = 70
WHITE_CONTRAST_MIN = 8.0
WHITE_MULTISLICE = True
USE_FOMO = True
FOMO_MODEL_PATH = '/flash/ball_fomo.tflite'
FOMO_THRESH = 0.75
FOMO_CLASSES = ('background', 'white', 'orange')
FOMO_HYBRID_ORANGE = False
FOMO_HYBRID_MS_WHITE = False
FOMO_ORANGE_DEDUP_PX = 16.0
FOMO_WHITE_FLOOR_CHECK = True
FOMO_WHITE_RING_PAD = 6
FOMO_WHITE_SPREAD_MAX = 28.0
FOMO_WHITE_LR_MAX = 20.0
FOMO_COLOR_CHECK = True
FOMO_COLOR_HALF_PX = 8
FOMO_WHITE_LMAX_MIN = 58.0
FOMO_WHITE_DLMAX_MIN = 6.0
FOMO_ORANGE_AMAX_MIN = 4.0
FOMO_ORANGE_BMAX_MIN = 16.0
FLOOR_CTX_HALF_PX = 18
FLOOR_CTX_STDEV_MAX = 11.5
FLOOR_BOT_STDEV_MAX = 7.5
FLOOR_BOT_L_MIN = 30.0
FLOOR_BOT_B_MIN = -12.0
_FOMO_STATE = [None, None, False]  # [model, postprocessor, init_tried]
WHITE_GROUND_Y_MIN = 73        # px | row for RANGE_MAX_MM=2500 mm
WHITE_L_SLICES = (46, 54, 62, 70, 76, 82)
WHITE_SLICE_PIX_MIN = 8        # px | find_blobs threshold per slice
WHITE_SLICE_AREA_MIN = 10      # px | min blob area for a slice hit
WHITE_SLICE_ROUND_MIN = 0.58   # -  | tighter than old 0.45 (real ball 0.87)
WHITE_SLICE_FILL_MIN = 0.55    # -  | real ball 0.72
WHITE_SLICE_ASPECT_MAX = 1.55  # -  | real ball 1.00
WHITE_RING_PAD = 5             # px | thickness of each of the 4 side strips
WHITE_DL4_MIN = 4.0            # L  | blob l_mean - max(sides) >= this
WHITE_DL4_UQ_MIN = 9.0         # L  | blob l_uq   - max(sides) >= this
WHITE_SIDE_SPREAD_MAX = 22.0   # L  | max(sides)  - min(sides) <= this (floor)
WHITE_LR_DIFF_MAX = 16.0       # L  | |L_left - L_right| <= this (symmetry)
WHITE_CHROMA_A_MAX = 12.0      # -  | |a_mean| <= this (neutral white)
WHITE_CHROMA_B_MAX = 14.0      # -  | |b_mean| <= this (neutral white)
WHITE_DEDUP_PX = 10.0          # px | collapse multi-slice hits of one ball
WHITE_DARK_SPAN = 30           # L | dark band floor = frame median - this
WHITE_DARK_TOP = 8             # L | dark band top   = frame median + this
WHITE_CAP_MIN = 10.0           # L | strip above the blob must beat the blob
WHITE_CAP_ROWS = 4             # px| height of that strip
WHITE_FLOOR_MIN = 5.0          # L | floor recovery required under the blob
WHITE_FLOOR_ROWS = 3           # px| height of the strip below the blob
SIZE_MIN_DARK = 0.4            # - | blob radius / model radius, dark-side pass
SIZE_MAX_DARK = 2.6            # -
WHITE_DARK_MASKS = []          # rebuilt every frame by adapted_colours()
WHITE_ROUND_MIN = 0.45
WHITE_FILL_MIN = 0.60
YELLOW_ROUND_MIN = 0.45
YELLOW_FILL_MIN = 0.72
YELLOW_CONTRAST_MIN = 18.0     # -  | chroma distance (dA,dB) from the frame mean
YELLOW_L_MARGIN = -14          # L floor relative to the frame median
YELLOW_L_FLOOR = 25
YELLOW_L_CEIL = 70
EXPOSURE_MIN_US = 8000
EXPOSURE_MAX_US = 40000
EXPOSURE_TARGET_MEDIAN = 48
EXPOSURE_HYSTERESIS = 5
EXPOSURE_STEP_US = 1000
EXPOSURE_UPDATE_FRAMES = 8
MIN_PIXELS = 15               # px | find_blobs pixels_threshold
MIN_AREA = 25                 # px | below this it is speckle (ball >= 25 px to 2.6 m)
MAX_AREA = 4000               # px | above this it is furniture/background
ROUND_MIN = 0.62              # -  | ball 0.85+, junk <= 0.58
ROUND_REF = 0.88              # -  | roundness at which the weight saturates to 1
ROUND_FLOOR = 0.30            # -  | weight at the roundness gate itself, not 0
ASPECT_MAX = 1.6              # -  | reject long thin blobs
MIN_AREA_FINE = 15            # px | white/yellow area floor = MIN_PIXELS
MIN_AREA_DARK = 8             # px | dark-side-only area floor
RANGE_MODEL_EXACT = True
CAM_HEIGHT_MM = 500.0
BALL_RADIUS_MM = 20.0        # CONFIRMED 2026-12-06: the ball measures 9..10 px
F_Y_QVGA_PX = 295.0
V_CENTRE_QVGA = 120.0
TILT_TAN = 0.3612055         # tan(19.86 deg) from the three-point fit; the
RANGE_MIN_MM = 535.0         # mm | frame's bottom edge; no brush blind zone
RANGE_MAX_MM = 2500.0        # a 2.5 m ball is ~4.7 px wide / ~18 px area, i.e.
BG_BORDER_PX = 3             # px | a ball on the ground never touches the edge
BG_FILL_MAX = 0.88           # -  | a disc fills at most pi/4 = 0.785 of its box
BG_FILL_MIN_PX = 12          # px | below this size the fill cap is not applied
BG_BBOX_FRAC = 0.45          # -  | a box this wide is a wall/table patch
SIZE_MIN = 0.5               # - | lower bound on blob radius / model radius
SIZE_MAX = 1.6               # - | upper bound (real balls measured 0.83..1.38)
FILL_MIN = 0.50               # -  | ball 0.74+, junk <= 0.47
FILL_MAX = 1.05
FIELD_ODD = [0]        # numeric fields that came back non-scalar


def val(obj, name, default=0):
    # One scalar field off a blob/struct, with every firmware quirk absorbed.
    # 2026-12-06 untethered field crash: a numeric blob field came back as a
    # tuple in a dark scene and int(tuple) raised TypeError inside the scan,
    # which killed the whole app on frame 3 - so the car never got a command.
    # A tuple is legitimately wanted ONLY where the caller passes default=None
    # (blob.rect), so every other non-scalar is replaced by the caller's own
    # default here.  This one guard covers every int(val(...)) site.
    try:
        x = getattr(obj, name)
        x = x() if callable(x) else x
    except Exception:
        return default
    if default is not None:
        try:
            float(x)
        except Exception:
            FIELD_ODD[0] += 1
            if FIELD_ODD[0] <= 4:
                print('FIELD_ODD name=%s type=%s val=%r default=%r'
                      % (name, type(x), x, default))
            return default
    return x


def frame_median(img):
    # OpenMV LAB statistics expose l_mean/l_median; firmware variants may expose
    # mean/median. Try all forms so adaptation does not silently fall back.
    try:
        s = img.get_statistics()
        value = val(s, "l_median", None)
        if value is None:
            value = val(s, "l_mean", None)
        if value is None:
            value = val(s, "median", None)
        if value is None:
            value = val(s, "mean", 48)
        return float(value)
    except Exception:
        return 48.0


def adapted_colours(median_l):
    # Orange: shift its single LAB list with the exposure.
    # White: in this camera a white ball reads as GREY and so does the floor
    # (measured 2026-12-01: whole frame L 43, A -2, B 1 -- every pixel matches a
    # fixed white mask). The only thing left that separates the ball from the
    # floor is that the ball is brighter than the ambient grey, so the L floor is
    # raised above the frame median instead of using fixed L bounds.
    shift = max(-18.0, min(18.0, float(median_l) - EXPOSURE_TARGET_MEDIAN))
    wlo = int(float(median_l) + WHITE_L_MARGIN)
    if wlo < WHITE_L_FLOOR:
        wlo = WHITE_L_FLOOR
    if wlo > WHITE_L_CEIL:
        wlo = WHITE_L_CEIL
    ylo = int(float(median_l) + YELLOW_L_MARGIN)
    if ylo < YELLOW_L_FLOOR:
        ylo = YELLOW_L_FLOOR
    if ylo > YELLOW_L_CEIL:
        ylo = YELLOW_L_CEIL
    # Dark-side band for white, rebuilt every frame from the same median.
    del WHITE_DARK_MASKS[:]
    dlo = int(float(median_l)) - WHITE_DARK_SPAN
    dhi = int(float(median_l)) + WHITE_DARK_TOP
    if dlo < 0:
        dlo = 0
    if dhi > dlo + 3 and dhi > 0:
        WHITE_DARK_MASKS.append(((dlo, dhi, -14, 14, -14, 14),))
    out = []
    for name, base in COLOURS:
        if name in MASK_MULTI:
            # White and yellow get the SAME treatment: every mask in the set,
            # never globally L-shifted, L floor tied to the frame median.
            floor = wlo if name == "white" else ylo
            sets = []
            for mask in base:
                rows = []
                for lo, hi, amin, amax, bmin, bmax in mask:
                    rows.append((max(int(lo), floor), int(hi), amin, amax,
                                 bmin, bmax))
                sets.append(tuple(rows))
            out.append((name, tuple(sets)))
            continue
        rows = []
        for lo, hi, amin, amax, bmin, bmax in base:
            bmin = max(2, int(bmin + shift * 0.10))
            rows.append((max(0, int(lo + shift)), min(100, int(hi + shift)),
                         amin, amax, bmin, bmax))
        out.append((name, rows))
    return tuple(out)


def local_contrast_ok(img, b, w, h):
    # A grey ball on a grey floor gives itself away by nothing but brightness.
    # Compare the blob against a padded patch around it and require a real
    # difference, so flat regions that happen to look round cannot pass.
    try:
        x = int(val(b, "x", 0)); y = int(val(b, "y", 0))
        si = img.get_statistics(roi=(x, y, w, h))
        pad = max(6, w // 2)
        xo = max(0, x - pad); yo = max(0, y - pad)
        wo = min(FRAME_W - xo, w + 2 * pad); ho = min(FRAME_H - yo, h + 2 * pad)
        if wo <= w or ho <= h:
            return True
        so = img.get_statistics(roi=(xo, yo, wo, ho))
        dl = float(val(si, "l_mean", 0)) - float(val(so, "l_mean", 0))
        # BRIGHT pass only: a candidate DARKER than its ring is not handled here,
        # it is owned by dark_side_ok()'s cap vote. abs(dl) let a dark patch
        # through this gate as if it were a lit ball (verify_circularity check 6).
        return dl >= WHITE_CONTRAST_MIN
    except Exception:
        # Never lose a real candidate because a statistic call failed.
        return True


def local_chroma_ok(img, b, w, h):
    # Symmetric of local_contrast_ok for yellow. A yellow ball separates itself
    # from a grey floor in B, not in L, so require a real (dA, dB) distance
    # between the blob and the frame as a whole. The reference is the WHOLE
    # FRAME, not a padded ring: a ball's own mirror reflection sits directly
    # under it and raises the ring's B, cancelling the difference being tested
    # (measured on the offline renderer: the blob reads B ~40 against a ring
    # that already reads ~25, while the frame reads B 4). A neutral patch that
    # happens to sit inside the yellow chroma window still cannot pass.
    # Fail-open, like the brightness check.
    try:
        x = int(val(b, "x", 0)); y = int(val(b, "y", 0))
        si = img.get_statistics(roi=(x, y, w, h))
        sf = img.get_statistics()
        da = float(val(si, "a_mean", 0)) - float(val(sf, "a_mean", 0))
        db = float(val(si, "b_mean", 0)) - float(val(sf, "b_mean", 0))
        return (da * da + db * db) ** 0.5 >= YELLOW_CONTRAST_MIN
    except Exception:
        # Never lose a real candidate because a statistic call failed.
        return True


def dark_side_ok(img, b, w, h):
    # Cap vote for a dark-side white candidate: a ping-pong ball is lit from
    # above, so the shadowed lower half that this pass detects must have a
    # BRIGHTER strip directly above it (its lit cap). Measured on
    # openmv_ball_full_20261206.jpg: the dark blob reads L ~40 while the 4 rows
    # above it read ~65..75. A dark floor patch, a cable or a shadow under a
    # chair has no such cap and is dropped here.
    try:
        x = int(val(b, "x", 0)); y = int(val(b, "y", 0))
        if y - WHITE_CAP_ROWS < 0:
            return False
        sb = img.get_statistics(roi=(x, y, w, h))
        base = float(val(sb, "l_mean", 0))
        sc = img.get_statistics(roi=(x, y - WHITE_CAP_ROWS, w, WHITE_CAP_ROWS))
        if float(val(sc, "l_mean", 0)) - base < WHITE_CAP_MIN:
            return False
        if y + h + WHITE_FLOOR_ROWS <= FRAME_H:
            sf = img.get_statistics(roi=(x, y + h, w, WHITE_FLOOR_ROWS))
            if float(val(sf, "l_mean", 0)) - base < WHITE_FLOOR_MIN:
                return False
        return True
    except Exception:
        # Never fail open here: the whole point of this gate is to reject, and a
        # broken statistic call would otherwise turn every dark patch into a
        # candidate. A rejected frame is cheaper than a runaway car.
        return False


def clip_ground_roi(roi):
    # Intersect scan ROI with the usable ground band (y >= WHITE_GROUND_Y_MIN).
    x = int(roi[0]); y = int(roi[1]); w = int(roi[2]); h = int(roi[3])
    y0 = y if y >= WHITE_GROUND_Y_MIN else WHITE_GROUND_Y_MIN
    y1 = y + h
    if y1 > FRAME_H:
        y1 = FRAME_H
    if w <= 0 or y1 <= y0:
        return None
    return (x, y0, w, y1 - y0)


def white_island_ok(img, b, w, h):
    # 2026-12-16 fail-closed 4-side isolated-island + floor-uniformity gate for
    # multi-slice white candidates.  Rejects wall/ladder/furniture highlights
    # (which sit on high-contrast object edges, spread 31..43) while accepting
    # a white ball sitting on any uniform floor (measured spread 4..5, dl4_uq +11).
    try:
        x = int(val(b, "x", 0)); y = int(val(b, "y", 0))
        pad = WHITE_RING_PAD
        if x < pad or y < pad or x + w + pad > FRAME_W:
            return False
        si = img.get_statistics(roi=(x, y, w, h))
        lb = float(val(si, "l_mean", 0))
        luq = float(val(si, "l_uq", lb))
        ab = float(val(si, "a_mean", 0))
        bb = float(val(si, "b_mean", 0))
        if abs(ab) > WHITE_CHROMA_A_MAX or abs(bb) > WHITE_CHROMA_B_MAX:
            return False
        sl = float(val(img.get_statistics(roi=(x - pad, y, pad, h)), "l_mean", 0))
        sr = float(val(img.get_statistics(roi=(x + w, y, pad, h)), "l_mean", 0))
        st = float(val(img.get_statistics(roi=(x, y - pad, w, pad)), "l_mean", 0))
        if abs(sl - sr) > WHITE_LR_DIFF_MAX:
            return False
        sides = [sl, sr, st]
        if y + h + pad <= FRAME_H:
            sb = float(val(img.get_statistics(roi=(x, y + h, w, pad)), "l_mean", 0))
            sides.append(sb)
        lmax = max(sides)
        lmin = min(sides)
        if (lmax - lmin) > WHITE_SIDE_SPREAD_MAX:
            return False
        if (lb - lmax) < WHITE_DL4_MIN:
            return False
        if (luq - lmax) < WHITE_DL4_UQ_MIN:
            return False
        if not floor_ctx_ok(img, float(x) + w * 0.5, float(y) + h * 0.5):
            return False
        return True
    except Exception:
        # Fail closed: an unjudgeable white patch must never lock the car.
        return False


def iter_white_multislice(img, roi=(0, 0, FRAME_W, FRAME_H)):
    # Scan stepped L slices independently in the ground band and deduplicate by
    # centre proximity so each white ball produces exactly one candidate.
    gnd_roi = clip_ground_roi(roi)
    if gnd_roi is None:
        return []
    kept = []
    dedup_r2 = WHITE_DEDUP_PX * WHITE_DEDUP_PX
    rmin = WHITE_SLICE_ROUND_MIN
    span = ROUND_REF - rmin
    if span < 1e-3:
        span = 1e-3
    for lo in WHITE_L_SLICES:
        mask = ((lo, 100, -14, 14, -14, 14),)
        try:
            blobs = img.find_blobs(mask, pixels_threshold=WHITE_SLICE_PIX_MIN,
                                   merge=False, roi=gnd_roi)
        except Exception:
            continue
        for b in blobs:
            area = int(val(b, "pixels", 0))
            w = int(val(b, "w", 0)); h = int(val(b, "h", 0))
            if area < WHITE_SLICE_AREA_MIN or area > MAX_AREA or w < 3 or h < 3:
                continue
            if float(max(w, h)) / float(min(w, h)) > WHITE_SLICE_ASPECT_MAX:
                continue
            fill = float(area) / float(max(1, w * h))
            if fill < WHITE_SLICE_FILL_MIN or fill > FILL_MAX:
                continue
            roundness = float(val(b, "roundness", 0.0))
            if roundness < rmin:
                continue
            if not white_island_ok(img, b, w, h):
                continue
            radius = min(w, h) * 0.5
            cx = float(val(b, "cx", 0)); cy = float(val(b, "cy", 0))
            d_mm, bg_ok = bg_flags(b, area, w, h, False)
            circ = (roundness - rmin) / span
            if circ < 0.0:
                circ = 0.0
            elif circ > 1.0:
                circ = 1.0
            shape = ROUND_FLOOR + (1.0 - ROUND_FLOOR) * circ
            score = (area + radius * 8.0) * shape + cy * 1.5
            item = (score, b, "white", (d_mm, bg_ok, circ))
            merged_idx = -1
            for idx in range(len(kept)):
                kx = float(val(kept[idx][1], "cx", 0))
                ky = float(val(kept[idx][1], "cy", 0))
                dx = cx - kx; dy = cy - ky
                if dx * dx + dy * dy <= dedup_r2:
                    merged_idx = idx
                    break
            if merged_idx >= 0:
                if score > kept[merged_idx][0]:
                    kept[merged_idx] = item
            else:
                kept.append(item)
    return kept


class FomoBlob(object):
    # Minimal blob adapter matching every field read via val(b, ...) in this driver.
    def __init__(self, x, y, w, h, cx, cy, pixels, roundness):
        self.x = int(x); self.y = int(y)
        self.w = int(w); self.h = int(h)
        self.cx = float(cx); self.cy = float(cy)
        self.pixels = int(pixels); self.roundness = float(roundness)
        self.rect = (self.x, self.y, self.w, self.h)


def _load_fomo():
    # Lazy one-shot loader. Returns (model, postprocessor) or (None, None).
    if not USE_FOMO:
        return None, None
    if _FOMO_STATE[2]:
        return _FOMO_STATE[0], _FOMO_STATE[1]
    _FOMO_STATE[2] = True
    try:
        import ml
        from ml.postprocessing.edgeimpulse import Fomo
        mdl = ml.Model(FOMO_MODEL_PATH, load_to_fb=True)
        post = Fomo(threshold=FOMO_THRESH)
        _FOMO_STATE[0] = mdl
        _FOMO_STATE[1] = post
    except Exception:
        _FOMO_STATE[0] = None
        _FOMO_STATE[1] = None
    return _FOMO_STATE[0], _FOMO_STATE[1]


def floor_ctx_ok(img, cx, cy):
    # Fast (<0.2 ms) 36x36 neighbourhood L stdev gate: balls sitting on open
    # floor tiles read stdev 2.7..8.2, while wrinkles/edges inside cluttered
    # baskets read 15+. If a ball sits directly in front of a dark vertical
    # barrier/wall (so the upper half of the 36x36 box hits the barrier), fall
    # back to the floor patch directly BELOW the ball (y+6..y+22), which must
    # be uniform (sd <= 7.5), bright enough (L >= 30), and non-deep-blue
    # (B >= -12, rejecting white text printed on dark-blue venue barriers).
    # Fails OPEN if stub image statistics do not expose l_stdev.
    if FLOOR_CTX_STDEV_MAX <= 0.0 or not hasattr(img, "get_statistics"):
        return True
    try:
        r = FLOOR_CTX_HALF_PX
        nx0 = max(0, int(cx) - r)
        ny0 = max(0, int(cy) - r)
        nw = min(FRAME_W - nx0, 2 * r)
        nh = min(FRAME_H - ny0, 2 * r)
        if nw < 8 or nh < 8:
            return True
        st = img.get_statistics(roi=(nx0, ny0, nw, nh))
        if not hasattr(st, "l_stdev"):
            return True
        sd = float(val(st, "l_stdev", -1.0))
        if sd < 0.0:
            return True
        if sd <= FLOOR_CTX_STDEV_MAX:
            return True
        # Lower-floor fallback for barrier-edge balls:
        bx0 = max(0, int(cx) - 14)
        by0 = min(FRAME_H - 1, int(cy) + 6)
        bw = min(FRAME_W - bx0, 28)
        bh = min(FRAME_H - by0, 16)
        if bw < 8 or bh < 6:
            return False
        stb = img.get_statistics(roi=(bx0, by0, bw, bh))
        if not hasattr(stb, "l_stdev"):
            return False
        sdb = float(val(stb, "l_stdev", 99.0))
        if sdb < 0.0 or sdb > FLOOR_BOT_STDEV_MAX:
            return False
        if hasattr(stb, "l_mean"):
            lb = float(val(stb, "l_mean", 0.0))
            if lb < FLOOR_BOT_L_MIN:
                return False
        if hasattr(stb, "b_mean"):
            bb = float(val(stb, "b_mean", 0.0))
            if bb < FLOOR_BOT_B_MIN:
                return False
        return True
    except Exception:
        return True


def fomo_white_floor_ok(img, cx, cy, diam):
    # Fast (<0.5 ms) floor-uniformity sanity check for FOMO white hits.
    # Evaluates the 3 floor sides (left, right, bottom; adds top only if bottom
    # is out of frame) so a white ball sitting right against a dark-blue barrier
    # above it is NOT rejected by the barrier's dark top strip, while high-
    # contrast white furniture/basin rims (|L-R| 25..30) stay rejected.
    # Fails OPEN if get_statistics is absent on stub images.
    if not FOMO_WHITE_FLOOR_CHECK or not hasattr(img, "get_statistics"):
        return True
    try:
        r = max(5, int(diam // 2) + 1)
        pad = FOMO_WHITE_RING_PAD
        x0 = max(0, int(cx) - r)
        y0 = max(0, int(cy) - r)
        bw = min(FRAME_W - x0, 2 * r)
        bh = min(FRAME_H - y0, 2 * r)
        if bw <= 0 or bh <= 0:
            return False
        sides = []
        sl = None; sr = None; sb = None
        if x0 >= pad:
            sl = float(val(img.get_statistics(roi=(x0 - pad, y0, pad, bh)), "l_mean", 0))
            sides.append(sl)
        if x0 + bw + pad <= FRAME_W:
            sr = float(val(img.get_statistics(roi=(x0 + bw, y0, pad, bh)), "l_mean", 0))
            sides.append(sr)
        if y0 + bh + pad <= FRAME_H:
            sb = float(val(img.get_statistics(roi=(x0, y0 + bh, bw, pad)), "l_mean", 0))
            sides.append(sb)
        if sb is None and y0 >= pad:
            sides.append(float(val(img.get_statistics(roi=(x0, y0 - pad, bw, pad)), "l_mean", 0)))
        if len(sides) < 2:
            return False
        if sl is not None and sr is not None and abs(sl - sr) > FOMO_WHITE_LR_MAX:
            return False
        if (max(sides) - min(sides)) > FOMO_WHITE_SPREAD_MAX:
            return False
        return True
    except Exception:
        return False


def fomo_ball_color_ok(img, cx, cy, name):
    # Fast (<0.2 ms) ball-center LAB sanity check on a 16x16 box around the
    # FOMO stride-8 centroid so dark casters, floor spots, or cyan/blue clutter
    # misclassified by FOMO are rejected. Fails OPEN on stub images without
    # l_max / a_max / b_max.
    if not FOMO_COLOR_CHECK or not hasattr(img, "get_statistics"):
        return True
    try:
        r = FOMO_COLOR_HALF_PX
        x0 = max(0, int(cx) - r)
        y0 = max(0, int(cy) - r)
        w = min(FRAME_W - x0, 2 * r)
        h = min(FRAME_H - y0, 2 * r)
        if w < 4 or h < 4:
            return True
        st = img.get_statistics(roi=(x0, y0, w, h))
        if name == "white":
            if not hasattr(st, "l_max"):
                return True
            lm = float(val(st, "l_max", -1.0))
            if lm < 0.0:
                return True
            if lm < FOMO_WHITE_LMAX_MIN:
                return False
            ox0 = max(0, int(cx) - 16)
            oy0 = max(0, int(cy) - 16)
            ow = min(FRAME_W - ox0, 32)
            oh = min(FRAME_H - oy0, 32)
            if ow >= 8 and oh >= 8:
                sto = img.get_statistics(roi=(ox0, oy0, ow, oh))
                if hasattr(sto, "l_median"):
                    omed = float(val(sto, "l_median", -1.0))
                    if omed >= 0.0 and (lm - omed) < FOMO_WHITE_DLMAX_MIN:
                        return False
            return True
        if name == "orange":
            if not (hasattr(st, "a_max") and hasattr(st, "b_max")):
                return True
            am = float(val(st, "a_max", -999.0))
            bm = float(val(st, "b_max", -999.0))
            if am < -900.0 or bm < -900.0:
                return True
            if am < FOMO_ORANGE_AMAX_MIN or bm < FOMO_ORANGE_BMAX_MIN:
                return False
            return True
        return True
    except Exception:
        return True


def iter_fomo_candidates(img, roi=(0, 0, FRAME_W, FRAME_H)):
    mdl, post = _load_fomo()
    if mdl is None or post is None:
        return None
    preds = mdl.predict([img], callback=post)
    rx = float(roi[0]); ry = float(roi[1])
    rx1 = rx + float(roi[2]); ry1 = ry + float(roi[3])
    out = []
    for cid in range(1, len(preds)):
        if cid >= len(FOMO_CLASSES):
            continue
        name = FOMO_CLASSES[cid]
        for box, conf in preds[cid]:
            bx = float(box[0]); by = float(box[1])
            bw = float(box[2]); bh = float(box[3])
            cx = bx + bw * 0.5
            cy = by + bh * 0.5
            if cx < rx or cx > rx1 or cy < ry or cy > ry1:
                continue
            d_mm = range_mm(cy)
            if cy < float(WHITE_GROUND_Y_MIN) or d_mm <= 0.0:
                BG_REJECTS["band"] = BG_REJECTS["band"] + 1
                continue
            # Grid box (22x22) reflects stride-8 resolution, not physical ball size;
            # synthesize expected diameter at d_mm so retention_ok/overlay stay consistent.
            diam = int(max(6.0, min(26.0, 2.0 * F_Y_QVGA_PX * BALL_RADIUS_MM / max(500.0, d_mm) + 0.5)))
            if not floor_ctx_ok(img, cx, cy):
                continue
            if not fomo_ball_color_ok(img, cx, cy, name):
                continue
            if name == "white" and not fomo_white_floor_ok(img, cx, cy, diam):
                continue
            x0 = int(max(0, min(FRAME_W - diam, int(cx - diam * 0.5))))
            y0 = int(max(0, min(FRAME_H - diam, int(cy - diam * 0.5))))
            area = int(0.785 * diam * diam)
            blob = FomoBlob(x0, y0, diam, diam, cx, cy, area, float(conf))
            bg_ok = True
            if d_mm < RANGE_MIN_MM or d_mm > RANGE_MAX_MM:
                BG_REJECTS["band"] = BG_REJECTS["band"] + 1
                bg_ok = False
            if (cx <= BG_BORDER_PX or cx >= FRAME_W - BG_BORDER_PX
                    or cy <= BG_BORDER_PX or cy >= FRAME_H - BG_BORDER_PX):
                BG_REJECTS["border"] = BG_REJECTS["border"] + 1
                bg_ok = False
            circ = float(conf)
            if circ < 0.0:
                circ = 0.0
            elif circ > 1.0:
                circ = 1.0
            score = (area + diam * 4.0) * circ + cy * 1.5
            out.append((score, blob, name, (d_mm, bg_ok, circ)))
    return out


def merge_lab_orange(fomo_out, lab_orange):
    # Fuse fast 1-px LAB orange detections with FOMO candidates.
    # Avoids stride-8 grid suppression when an orange ball sits next to a white
    # ball, and prefers the exact LAB centroid when both detect the same orange ball.
    if not lab_orange:
        return fomo_out
    r2 = FOMO_ORANGE_DEDUP_PX * FOMO_ORANGE_DEDUP_PX
    w_r2 = 12.0 * 12.0
    out = list(fomo_out)
    for item in lab_orange:
        ox = float(val(item[1], "cx", 0))
        oy = float(val(item[1], "cy", 0))
        replaced = False
        for idx in range(len(out)):
            ex = float(val(out[idx][1], "cx", 0))
            ey = float(val(out[idx][1], "cy", 0))
            dx = ox - ex; dy = oy - ey
            d2 = dx * dx + dy * dy
            if out[idx][2] == "orange" and d2 <= r2:
                out[idx] = item
                replaced = True
                break
            if out[idx][2] == "white" and item[3][1] and d2 <= w_r2:
                out[idx] = item
                replaced = True
                break
        if not replaced:
            out.append(item)
    return out


def merge_ms_white(cands, ms_white):
    # Supplement FOMO with full-QVGA multi-slice white detections for distant
    # 5..7 px white balls that shrink below 3 px in 160x120 FOMO input.
    if not ms_white:
        return cands
    r2 = FOMO_ORANGE_DEDUP_PX * FOMO_ORANGE_DEDUP_PX
    out = list(cands)
    for item in ms_white:
        wx = float(val(item[1], "cx", 0))
        wy = float(val(item[1], "cy", 0))
        dup = False
        for ex_item in out:
            ex = float(val(ex_item[1], "cx", 0))
            ey = float(val(ex_item[1], "cy", 0))
            dx = wx - ex; dy = wy - ey
            if dx * dx + dy * dy <= r2:
                dup = True
                break
        if not dup:
            out.append(item)
    return out


def scan_candidates(img, adaptive, roi=(0, 0, FRAME_W, FRAME_H)):
    # Live candidate entry used by weak_run().  3-way hybrid when USE_FOMO is
    # True and /flash/ball_fomo.tflite loads:
    #   1) FOMO (white + orange, gated by 36x36 floor stdev + 4-side ring),
    #   2) fast ~8 ms LAB orange (exact 1-px centroid, immune to grid crowding),
    #   3) full-QVGA multi-slice white (catches 1.3..2.3 m tiny white balls,
    #      also gated by 36x36 floor stdev; ~4 ms inside locked scan_roi).
    if USE_FOMO:
        fomo_out = iter_fomo_candidates(img, roi)
        if fomo_out is not None:
            if FOMO_HYBRID_ORANGE:
                orange_only = tuple(c for c in adaptive if c[0] == "orange")
                if orange_only:
                    lab_o = list(iter_gated_blobs(img, orange_only, roi))
                    fomo_out = merge_lab_orange(fomo_out, lab_o)
            if FOMO_HYBRID_MS_WHITE and WHITE_MULTISLICE:
                ms_w = iter_white_multislice(img, roi)
                fomo_out = merge_ms_white(fomo_out, ms_w)
            return fomo_out
    if not WHITE_MULTISLICE:
        return list(iter_gated_blobs(img, adaptive, roi))
    non_white = tuple(c for c in adaptive if c[0] != "white")
    out = list(iter_gated_blobs(img, non_white, roi))
    out.extend(iter_white_multislice(img, roi))
    return out


def iter_gated_blobs(img, colours=None, roi=(0, 0, FRAME_W, FRAME_H)):
    # Every blob that survives the gates, as (score, blob, name, info) with
    # info = (d_mm, bg_ok). Kept separate from the selection step so one scan
    # per frame feeds the logic, the overlay and the per-colour counters.
    # roi: search window, defaulting to the whole frame.  find_blobs still
    # returns IMAGE-absolute coordinates - the same convention track_balls.py
    # relies on for its roi-limited refine pass - so NO offset is applied here.
    for name, thresholds in (colours if colours is not None else COLOURS):
        # White and yellow use multiple LAB masks; orange stays a single list.
        mask_sets = thresholds if name in MASK_MULTI else (thresholds,)
        entries = [(m, False) for m in mask_sets]
        if name == "white":
            # The dark-side pass: same gates, one extra vote, wider size window.
            entries += [(m, True) for m in WHITE_DARK_MASKS]
        for mask, is_dark in entries:
            try:
                # White must NOT be merged: the ball's blob otherwise fuses
                # with neighbouring bright patches and its fill/shape is lost
                # (measured: merged 245x219 fill 0.40 vs 21x15 fill 0.73 alone).
                # The dark-side pass needs its own find_blobs floor: at 2.0 m a
                # 40 mm ball is 5.9 px across, so its shadowed band is only
                # 8..12 px and MIN_PIXELS = 15 would hide it before any gate
                # could look at it. The votes in dark_side_ok() are the filter.
                blobs = img.find_blobs(
                    mask,
                    pixels_threshold=(MIN_AREA_DARK if is_dark else MIN_PIXELS),
                    merge=(name not in MASK_MULTI), roi=roi)
            except Exception:
                continue
            for b in blobs:
                # Blob objects on this OpenMV build do not expose a_mean/b_mean;
                # use geometry and fill gates instead of reading unsupported fields.
                area = int(val(b, "pixels", 0))
                w = int(val(b, "w", 0)); h = int(val(b, "h", 0))
                if is_dark:
                    amin_area = MIN_AREA_DARK
                elif name in MASK_MULTI:
                    amin_area = MIN_AREA_FINE
                else:
                    amin_area = MIN_AREA
                if area < amin_area or area > MAX_AREA or w <= 0 or h <= 0:
                    continue
                if float(max(w, h)) / float(min(w, h)) > ASPECT_MAX:
                    continue
                # Reject large flat colour patches and sparse background noise.
                fill = float(area) / float(max(1, w * h))
                rmin = ROUND_MIN
                fmin = FILL_MIN
                if name == "white":
                    rmin = WHITE_ROUND_MIN
                    fmin = WHITE_FILL_MIN
                if name == "yellow":
                    rmin = YELLOW_ROUND_MIN
                    fmin = YELLOW_FILL_MIN
                if fill < fmin or fill > FILL_MAX:
                    continue
                # Read ONCE: the same value is the hard gate AND the weight.
                roundness = float(val(b, "roundness", 0.0))
                if roundness < rmin:
                    continue
                # White/grey candidates need the extra brightness check; orange
                # already separates itself by chroma. A dark-side candidate
                # replaces the brightness check with the cap vote, and keeps the
                # looser size window.
                if name == "white":
                    if is_dark:
                        if not dark_side_ok(img, b, w, h):
                            continue
                    elif WHITE_CONTRAST_MIN > 0.0:
                        if not local_contrast_ok(img, b, w, h):
                            continue
                if name == "yellow" and YELLOW_CONTRAST_MIN > 0.0:
                    if not local_chroma_ok(img, b, w, h):
                        continue
                radius = min(w, h) * 0.5
                cy = float(val(b, "cy", 0))
                # Range comes from the ground plane, not from the blob size.
                d_mm, bg_ok = bg_flags(b, area, w, h, is_dark)
                # The score is kept ONLY as a tie-break and for the log; the
                # distance cue is now d_mm, used by pick_nearest.
                # CIRCULARITY WEIGHT: circ is 0 at this colour's own roundness
                # gate and 1 at ROUND_REF. The AREA term is what decides between
                # two blobs of one colour, so it is the term the weight multiplies;
                # radius is a size cue too and is wrapped with it, while cy is a
                # position cue and stays raw.
                span = ROUND_REF - rmin
                if span < 1e-3:
                    span = 1e-3
                circ = (roundness - rmin) / span
                if circ < 0.0:
                    circ = 0.0
                elif circ > 1.0:
                    circ = 1.0
                shape = ROUND_FLOOR + (1.0 - ROUND_FLOOR) * circ
                yield ((area + radius * 8.0) * shape + cy * 1.5, b, name,
                       (d_mm, bg_ok, circ))


def draw_ball_overlay(img, blob):
    # Best-effort OpenMV overlay; drawing failures must never affect driving.
    try:
        rect = val(blob, 'rect', None)
        if rect is not None:
            img.draw_rectangle(rect, color=(255, 0, 0), thickness=1)
    except Exception:
        pass
    try:
        cx = int(val(blob, 'cx', 0)); cy = int(val(blob, 'cy', 0))
        w = int(val(blob, 'w', 0)); h = int(val(blob, 'h', 0))
        radius = max(1, min(w, h) // 2)
        img.draw_circle(cx, cy, radius, color=(0, 255, 0), thickness=1)
    except Exception:
        pass


def range_mm(cy):
    # Ground-plane range of a BALL CENTRE at row cy, in QVGA. A value <= 0.0
    # means "at or above the horizon or below the model's reach": the row
    # cannot be a ball lying on the ground inside the usable band.
    # Exact tilted-plane projection, see the model comment above the constants.
    u = float(cy) - V_CENTRE_QVGA
    h = CAM_HEIGHT_MM - BALL_RADIUS_MM
    if RANGE_MODEL_EXACT:
        num = h * (F_Y_QVGA_PX - u * TILT_TAN)
        den = u + F_Y_QVGA_PX * TILT_TAN
    else:
        num = h * F_Y_QVGA_PX
        den = u + F_Y_QVGA_PX * TILT_TAN
    if num <= 0.0 or den <= 0.5:
        return -1.0
    return num / den
BG_REJECTS = {"border": 0, "huge": 0, "band": 0, "fill": 0, "size": 0}


def border_touch(b, w, h):
    # A blob clipped by the frame edge: the signature of a ball that is leaving
    # the field of view, and the one background rule that must NOT veto a locked
    # ball on its way out.
    x = int(val(b, "x", 0)); y = int(val(b, "y", 0))
    return (x <= BG_BORDER_PX or y <= BG_BORDER_PX
            or x + w >= FRAME_W - BG_BORDER_PX
            or y + h >= FRAME_H - BG_BORDER_PX)


def bg_flags(b, area, w, h, dark=False):
    # Cheap background-patch rejection, evaluated while ACQUIRING only (see the
    # constants for the measurements behind every rule). Returns
    # (d_mm, bg_ok) and bumps the counters printed in the 1 Hz log line.
    x = int(val(b, "x", 0)); y = int(val(b, "y", 0))
    fill = float(area) / float(max(1, w * h))
    d_mm = range_mm(float(val(b, "cy", 0)))
    ok = True
    touches = border_touch(b, w, h)
    if touches:
        BG_REJECTS["border"] = BG_REJECTS["border"] + 1
        ok = False
    if w > BG_BBOX_FRAC * FRAME_W or h > BG_BBOX_FRAC * FRAME_H:
        BG_REJECTS["huge"] = BG_REJECTS["huge"] + 1
        ok = False
    if fill > BG_FILL_MAX and w >= BG_FILL_MIN_PX and h >= BG_FILL_MIN_PX:
        BG_REJECTS["fill"] = BG_REJECTS["fill"] + 1
        ok = False
    if d_mm <= 0.0 or d_mm < RANGE_MIN_MM or d_mm > RANGE_MAX_MM:
        BG_REJECTS["band"] = BG_REJECTS["band"] + 1
        ok = False
    elif d_mm > 0.0:
        # Is the blob as big as a ball at the range it claims? A patch on a
        # bright wall or table sits low in the frame (so it "is" near) while
        # being far wider than a 40 mm ball at that range.
        r_model = F_Y_QVGA_PX * BALL_RADIUS_MM / d_mm
        ratio = (0.25 * float(w + h)) / r_model
        smin, smax = (SIZE_MIN_DARK, SIZE_MAX_DARK) if dark else (SIZE_MIN, SIZE_MAX)
        if ratio < smin or ratio > smax:
            BG_REJECTS["size"] = BG_REJECTS["size"] + 1
            ok = False
    return d_mm, ok


def init_camera():
    cam = S.CSI()
    cam.reset(); cam.pixformat(S.RGB565); cam.framesize(S.QVGA)
    try:
        cam.auto_gain(False); cam.auto_whitebal(False)
        cam.auto_exposure(False, exposure_us=cfg.EXPOSURE_US)
    except Exception:
        pass
    return cam


def detect(cam, img, frame_no, exposure_us, draw=False, include_quality=False):
    # One full QVGA image. Return pixel triples and updated exposure.
    median_l = frame_median(img)
    adaptive = adapted_colours(median_l)
    if frame_no % EXPOSURE_UPDATE_FRAMES == 0:
        delta = median_l - EXPOSURE_TARGET_MEDIAN
        if abs(delta) > EXPOSURE_HYSTERESIS:
            step = -EXPOSURE_STEP_US if delta > 0 else EXPOSURE_STEP_US
            exposure_us = max(EXPOSURE_MIN_US, min(EXPOSURE_MAX_US, exposure_us + step))
            try:
                cam.auto_exposure(False, exposure_us=exposure_us)
            except Exception:
                pass
    cands = scan_candidates(img, adaptive)
    targets = []
    for _, blob, name, info in cands:
        # Same eligibility checks as the original acquisition path.
        if info[0] <= 0.0 or not info[1]:
            continue
        cx = int(val(blob, 'cx', 0))
        cy = int(val(blob, 'cy', 0))
        color = 1 if name == 'white' else (2 if name == 'orange' else 0)
        if include_quality:
            targets.append((cx, cy, color, info[2]))
        else:
            targets.append((cx, cy, color))
        if draw:
            draw_ball_overlay(img, blob)
    return targets, exposure_us
