# pingpong_pid_drive.py - lightweight OpenMV ping-pong ball driver
# VERSION 2026-12-07 21:00
#   * INSTRUMENTATION + two default-OFF safety switches.  WHY: the 2026-12-06
#     field run left acceptance P7 (stop within 1000 +/- 200 ms) with a DERIVED
#     number and no measured STOP timestamp, and left no command timeline in
#     run.log at all.  Both are in the log now, in the exact formats that the
#     2026-12-07 read_runlog.py companion already parses (log line contract):
#       STOP sent t=<ms> ms reason=<lost|crash|exit|user> lost_ms=<lost_ms>
#       CMD <cmd> t=<ms> ms
#   * (a) one STOP line per real stop event.  Producers in THIS file:
#     reason=lost (the locked ball has been gone for STOP_AFTER_LOST_MS, with
#     lost_ms measured from the last detection) and reason=crash (the blob scan
#     threw and the driver held with $TZ!).  reason=exit and reason=user belong
#     to the format but have no producer here: this file has no exit path, the
#     LAUNCHER owns those (main.py already logs its own crash and stop-by-user
#     events into the same run.log through the print hook).
#   * (b) one CMD line per command CHANGE, printed by send_cmd().  A repeat and
#     the KEEPALIVE re-send print nothing, so the CMD lines ARE the transitions.
#     $TZ! is included on purpose: it is the other end of the timeline and
#     send_cmd() is the single choke point, so the line set stays authoritative.
#   * (c) $WAKE! once at start-up, behind WAKE_ON_START (default True).  Its
#     semantics were READ from the firmware source, not remembered:
#     USER/z_main.c 499-502 ($WAKE!) and 523-526 ($TZ!) carry the SAME body -
#     ai_mode = 0; car_run(0,0,0,0); beep_on_times(1,100); - so $WAKE! adds no
#     side effect that the start-up $TZ! sent just below it does not already
#     have.  The one extra observable is a second 100 ms beep; set
#     WAKE_ON_START False to drop it (the whole rollback for (c)).
#   * (d) ALIVE_MS = 0 (OFF) - serial heartbeat for the new mainboard deadman.
#   * (e) TURN_ESCAPE_MS = 0 (OFF) - escape a stalled in-place turn.
#   * DELIBERATELY UNCHANGED: KEEPALIVE_MS = 1000 and its send semantics, the
#     $TZ! 'send twice 20 ms apart, then one extra' stop, STOP_AFTER_LOST_MS,
#     TURN_DEADZONE_PX and every tuning constant.  (d) and (e) ship OFF so the
#     next field run tests the KEEPALIVE fix alone (single-variable discipline).
# VERSION 2026-12-06 16:30
#   * MOUNT CHANGED (user-confirmed on site 2026-12-06): lens centre 500 mm
#     above the ground, tilted DOWN 12 deg. All the 2026-11-23 numbers are
#     deleted: CAM_HEIGHT_MM 346.0 -> 500.0, V_HORIZON_PX 189.6 -> 114.59,
#     V_HORIZON_QVGA_PX 94.8 -> 57.30; F_Y stays 590 (VGA) / 295 (QVGA).
#     The old ten-point sweep CAL_TABLE_VGA belongs to the old bracket and is
#     SUPERSEDED; printing a residual against it would be misleading, so the
#     start-up print is now the new model's own row table, marked UNCALIBRATED
#     (no field sweep has been done on this mount).
#   * Range uses the EXACT tilted-plane projection
#     d = h (F cos t - u sin t) / (u cos t + F sin t)   (u = cy - 120 QVGA)
#     which reduces to h (F - u tan t) / (u + F tan t). The project's legacy
#     vision_config.row_to_range_mm() uses the paraxial form h F / (u + F tan t),
#     which drops the (1 + tan(beta) tan t) factor: harmless (2%) on the old
#     346 mm mount, but 5.7% high at 1.0 m and 8.6% high at the bottom row on
#     this mount. RANGE_MODEL_EXACT selects the form and both are PRINTED.
#   * RANGE_MIN_MM 1000 -> 800 mm: the old 1.0 m "brush blind zone" came from
#     the 346/189.6 geometry. On this mount the brush top (281 mm, 200 mm in
#     front of the lens) projects to row ~331 and is not in frame at all, and
#     the bottom row 239 is ~712 mm.
# VERSION 2026-12-06 13:20
#   * YELLOW is now a first-class colour with its own mask set, the same
#     temporal filter and the same confirm/lock/retention path as white, plus
#     a chroma contrast check. Audit 2026-12-06: with no yellow mask at all
#     the driver was BLIND to a rendered yellow ball at every exposure, while
#     the orange ball was detected at gain 1.00/0.80/0.60/0.45
#     (01_code/demo/pc/bench_driver.py parity sweep).
#   * Acquisition is NEAREST FIRST on the measured ground-plane range
#     d_mm = (CAM_HEIGHT_MM - BALL_RADIUS_MM) * F_Y_PX / (cy - V_HORIZON_PX)
#     (README section 8, 10 points, residual -1.52%..+0.83% measured offline),
#     not on the old area/row score, which landed on wall and table patches in
#     the bench frames (the real 1.2 m ball was never selected).
#   * Real background-patch rejection during ACQUISITION only: border touch,
#     over-large bbox, disc-fill upper bound and out-of-band range. Measured
#     on 142 gated candidates: 73/106 patches removed, 0 real 1.2..2.5 m balls
#     lost (the one real candidate it drops sits at 0.70 m, behind the brush).
#   * While locked the car STEERS by bearing: ball left -> $ZZ!, ball right
#     -> $YZ!, inside the dead zone -> $QJ!. The lock coasts on a velocity
#     prediction for 600 ms and only 1000 ms with no detection stops the car.
#   * 1 Hz log line with lock colour, range, bearing, command and per-colour
#     accepted-candidate counts, so an untethered run.log explains itself.
# VERSION 2026-12-01 11:35
#   * FIX: this firmware needs coordinate TUPLES for draw_rectangle/
#     draw_circle/draw_string. The red lock box and green circle were throwing
#     TypeError and being swallowed, so a good lock looked like 'only yellow'.
#     Draw failures now print once (DRAW_FAIL) instead of passing silently.
#   * Gates now set from measured ball vs junk metrics on this scene:
#     roundness >= 0.62, fill >= 0.50, area 25..4000, aspect <= 1.6.
#   * FIX: white blobs must NOT be merged -- merge=True fused the ball with a
#     neighbouring bright patch and its shape was lost (merged 245x219 fill
#     0.40, roundness 0.23). Unmerged the ball reads 23x24 px, roundness 0.84.
#   * White ball reads GREY in this camera and so does the whole floor, so the
#     white L floor is now adaptive (frame median + 10) and grey/white
#     candidates must also differ in brightness from their surroundings.
#   * Flicker filter STABLE_HITS=5 drops intermittent colour patches before
#     they are even drawn; 1 s sticky yellow confirmation, then red lock;
#     stop is resumable. See the LOCKED log line for the lock moment.
# PURE ASCII, LF, no BOM. Standalone replacement for the legacy demo algorithm.
# Uses CSI/vision_config compatible interfaces and UART3 mainboard commands.
import time
import csi as S
import vision_config as cfg

# White is primary; orange remains a useful fallback.
# White gets several deliberately unshifted masks.  A global L shift can move
# the ball below the floor/background boundary, so white candidates never use
# adapted_colours(); each mask is filtered by neutral chroma and round shape.
WHITE_MASKS = tuple(getattr(cfg, "WHITE_THRESHOLDS_MULTI", (
    cfg.WHITE_THRESHOLDS,
    ((35, 100, -14, 14, -14, 14),),
    ((28, 78, -10, 10, -10, 10),),
)))
# YELLOW (added 2026-12-06). Yellow used to have NO mask at all: it was only
# ever seen by accident through the orange mask's A >= 4 edge, which the audit
# measured as zero useful detections (bench_driver.py parity sweep: a rendered
# yellow ball at 1200 mm gave ZERO blobs at gain 1.00 / 0.80 / 0.60 / 0.45,
# while the orange ball gave 252..314 px at those same four exposures).
# Where the numbers come from: the chroma window is cfg.YELLOW_THRESHOLDS,
# which vision_config.py itself marks UNCALIBRATED, with its L floor lowered
# from 60 to the measured 35. A rendered yellow ball's disc spans
# L 20.5..98.6, B 15.4..68.2 and A -12.9..0.9, so the original L >= 60 keeps
# only 46% of it, the first mask below keeps 46% at the wider chroma window and
# the second widens A and B to keep 61%. NOT MEASURED ON A REAL YELLOW BALL:
# no capture in this repository contains one (openmv_*.jpg and v4_frames_* hold
# a white or an orange ball), so these two masks are measurements of the OFFLINE
# RENDERER, not of the camera. Re-measure with the Threshold Editor before
# field use.
YELLOW_MASKS = tuple(getattr(cfg, "YELLOW_THRESHOLDS_MULTI", (
    ((35, 100, -20, 10, 30, 80),),
    ((35, 100, -30, 20, 20, 95),),
)))
# Multi-mask colours get the white treatment: several unshifted masks, an
# adaptive L floor and no global L shift (see adapted_colours).
# 2026-12-11 LATENCY: the yellow set is RETIRED from the scan.  ITTF Laws of
# Table Tennis 2.3.3 permit exactly two ball colours - "white or orange, and
# matt" - for the 40 mm ball this driver is calibrated to (BALL_RADIUS_MM=20.0),
# and the operator confirmed the ball he had been calling "yellow" IS the orange
# one.  Yellow therefore only ever cost work: TWO whole-frame find_blobs passes
# per frame, driven by the masks this very file flags as measured on the offline
# renderer and NOT on a real ball.  YELLOW_* and COLOUR_NAMES are kept, so the
# STATE line still prints yellow=0 (proof the set is off) and this is one line
# to reverse.
MASK_MULTI = ("white",)
COLOURS = (("white", WHITE_MASKS), ("orange", cfg.ORANGE_THRESHOLDS))
FRAME_W = 320
FRAME_H = 240
# Grey-ball tuning (see adapted_colours): the ball must read brighter than the
# ambient grey by this much, and must differ from its own surroundings.
WHITE_L_MARGIN = -6            # L floor relative to the frame median
WHITE_L_FLOOR = 30
WHITE_L_CEIL = 70
WHITE_CONTRAST_MIN = 8.0
# 2026-12-16 MULTI-SLICE WHITE DETECTOR (measured on real room capture
# probe_20261216_two_balls.jpg, QVGA 320x240, exp 24 ms):
#   * Dark furniture pulls frame median down to 43 while open grey floor tiles
#     read L=64..69 and the real white ball peaks at L=86 (+20 over the tile).
#     Any single global threshold tied to frame median (e.g. wlo=37) merges the
#     white ball into the floor tile as one giant blob and drops it, while
#     WHITE_DARK_MASKS locks onto dark shadows in dim scenes (med=2..6).
#   * Solution: scan stepped L slices independently inside the ground band
#     (y >= WHITE_GROUND_Y_MIN = 73, i.e. d <= 2500 mm; OpenMV find_blobs unions
#     overlapping rows inside one call, so slices are scanned separately, ~43 ms
#     total), deduplicate across slices, and judge every white candidate with
#     fail-closed 4-side isolated-island + floor-uniformity checks:
#       real white ball : rn=0.87 fi=0.72 dl4=+5 dl4_uq=+11 sides=(65,63,64,68) spread=5
#       ladder noise 1-3: spread=31..43, |L-R|=18..21 -> all rejected.
WHITE_MULTISLICE = True
# 2026-12-16 (3): INT8 FOMO DETECTOR (/flash/ball_fomo.tflite, 31.6 KB, 120x160->15x20x3).
# Trained locally on 135 real floor images (val int8 F1: white=1.000, orange=0.962 @0.85;
# live OpenMV H7 Plus benchmark: 110 ms/frame = 9.1 fps, 3.84 MB RAM free, 10/10 on both
# white and orange with 0/10 false positives against cluttered dorm background).
# Falls back cleanly to LAB (orange + WHITE_MULTISLICE) when the model file or OpenMV `ml`
# module is absent (e.g. offline PC verification suites or rollback via USE_FOMO=False).
USE_FOMO = True
FOMO_MODEL_PATH = '/flash/ball_fomo.tflite'
FOMO_THRESH = 0.75
FOMO_CLASSES = ('background', 'white', 'orange')
# 2026-12-16 (4): Hybrid FOMO + LAB orange + 4-side white floor gate.
# Measured live on probe_20261216_fomo_3balls.jpg (2 white + 1 orange + white basin):
#   * Real white balls on floor : 4-side spread = 7.7..9.7,  |L-R| = 6.4..8.1
#   * White laundry basin rim   : 4-side spread = 48.3..71.2, |L-R| = 25.2..29.5
#   * Shadowed orange ball 18px next to white ball: LAB orange detects at exact
#     (163.3, 145.7) in ~8 ms with zero stride-8 grid suppression.
# 2026-12-21: disable LAB orange / multi-slice white bypasses when FOMO is
# active (field audit showed both bypasses injected 36% of venue false locks
# and bypassed FOMO negative training; pure FOMO also boosts FPS to ~7.5-8).
# Helpers stay intact for instant rollback via flipping either flag to True.
FOMO_HYBRID_ORANGE = False
FOMO_HYBRID_MS_WHITE = False
FOMO_ORANGE_DEDUP_PX = 16.0
FOMO_WHITE_FLOOR_CHECK = True
FOMO_WHITE_RING_PAD = 6
FOMO_WHITE_SPREAD_MAX = 28.0
FOMO_WHITE_LR_MAX = 20.0
# 2026-12-21: ball-center LAB sanity gate for FOMO hits (measured across all
# 426 real venue white balls & 109 orange balls in 16x16 box absorbing stride-8
# offset: white p01 l_p90=66.3, dl_p90=+6.8; orange p01 a_p90=7.8, b_p90=19.8).
FOMO_COLOR_CHECK = True
FOMO_COLOR_HALF_PX = 8
FOMO_WHITE_LMAX_MIN = 58.0
FOMO_WHITE_DLMAX_MIN = 6.0
FOMO_ORANGE_AMAX_MIN = 4.0
FOMO_ORANGE_BMAX_MIN = 16.0
# 2026-12-16 (5): 36x36 neighbourhood L stdev floor-uniformity gate.
# Measured across all 135 real labeled white balls (97.8% <= 7.7, p95=7.1) and
# all 127 real orange balls (100% <= 8.2, p95=7.1) vs white laundry basin
# clutter (white wrinkle=15.1, beige cloth=15.5).
FLOOR_CTX_HALF_PX = 18
FLOOR_CTX_STDEV_MAX = 11.5
# 2026-12-17: lower-floor fallback for balls sitting right against a dark venue
# barrier or wall (36x36 centered box straddles the barrier -> sd36 17..19,
# while the floor patch directly below the ball stays uniform sd_bot 2.2..3.4,
# L_bot 67..79, B_bot +1.9..+7.4). Still rejects white text on deep-blue
# barriers (L_bot 20..32, B_bot -21..-24) and wrinkled baskets (sd_bot 12+).
# Measured across all 562 labeled white balls (dorm + venue): 70.8% -> 98.6%.
FLOOR_BOT_STDEV_MAX = 7.5
FLOOR_BOT_L_MIN = 30.0
FLOOR_BOT_B_MIN = -12.0
_FOMO_STATE = [None, None, False]  # [model, postprocessor, init_tried]
WHITE_GROUND_Y_MIN = 73        # px | row for RANGE_MAX_MM=2500 mm
# 2026-12-16 (2): added 54 and 62 (step 6..8 instead of 12) after live capture
# probe_20261216_scene2.jpg showed a real white ball at L=61..68 falling inside
# the old 58..70 gap.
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
# Dark-side white detection (added 2026-12-06 from the REAL capture
# openmv_ball_full_20261206.jpg, QVGA 320x240, ball at (176,130), exposure
# 32352 us). MEASURED on that frame: the floor around the ball is L 63..66 and
# neutral; the ball's lit cap peaks at L 75, only +7 over that floor, while its
# shadowed lower half drops to L 33..58, i.e. -10..-30. With the absolute white
# mask the floor and the ball therefore become ONE 38370 px blob (bbox 298x173,
# centre (174,166)) and the ball is never a candidate at all - no shape gate can
# recover a blob that was never separated. The fix is a second, dark-side pass:
# a narrow band BELOW the frame median (which the floor cannot enter) plus a cap
# vote, because the ball's lit top sits directly above its shadowed bottom.
# Offsets are relative to the frame median, so this also survives an exposure
# change; the absolute white masks stay for genuinely bright white balls.
# The band was tuned on that frame's pixel map, not guessed. Measured there:
#   frame median L 47; the ball's shadowed half spans L 33..58 rows 128..134,
#   cols 173..181 (9x7), with a up to -7 and b up to +13 -- so the chroma window
#   must stay at least +-14 or the warm shadow is cut off, and the band top must
#   reach the median + 8 or the region collapses to a 6x3 sliver whose aspect
#   (2.0) fails ASPECT_MAX and is thrown away (that was the first attempt).
#   The near floor reads 61..68, i.e. it stays ~6..13 L ABOVE the band top,
#   and the distant floor/wall reads 20..45, i.e. below the band floor: neither
#   can enter the band as a connected region around the ball.
#   Cap vote measured on the same pixels: blob L ~40, the 4 rows above ~65..75,
#   so +25. The threshold is set at 10, well above the +6..+8 a soft shadow
#   edge would show, because the whole point is to tell a lit sphere from a
#   shadow band.
WHITE_DARK_SPAN = 30           # L | dark band floor = frame median - this
WHITE_DARK_TOP = 8             # L | dark band top   = frame median + this
WHITE_CAP_MIN = 10.0           # L | strip above the blob must beat the blob
WHITE_CAP_ROWS = 4             # px| height of that strip
# Second vote, and the one that keeps dark pockets out: a ball's shadowed half
# sits ON the floor, so the rows just BELOW it must return to floor brightness.
# Measured: real ball (openmv_ball_full) blob L ~40 with rows 135..138 at 61..63
# (+21), which passes; the round dark pocket of the real mount frame at
# (124,140) has rows 145..148 at ~15..45 (below its own level), so it is
# dropped here while its cap vote and shape had both passed. A ball at the very
# bottom edge has no rows below; that case is left to the range band (it would
# be nearer than RANGE_MIN_MM anyway), so this vote fails OPEN there.
WHITE_FLOOR_MIN = 5.0          # L | floor recovery required under the blob
WHITE_FLOOR_ROWS = 3           # px| height of the strip below the blob
# The dark side is a FRAGMENT of the ball, and the ball's true diameter is not
# settled yet (40 mm ping-pong vs the ~75 mm ball in that capture, 2026-12-06
# user measurement pending). The size-vs-range window is therefore deliberately
# looser for dark-side candidates and the cap vote plus the shape gates do the
# work; SIZE_MIN/SIZE_MAX stay tight for the bright masks that produced the
# 2026-12-06 ladder-tread false positive.
SIZE_MIN_DARK = 0.4            # - | blob radius / model radius, dark-side pass
SIZE_MAX_DARK = 2.6            # -
WHITE_DARK_MASKS = []          # rebuilt every frame by adapted_colours()
# The white ball on the black cloth measured 21x15 px, roundness 0.46, fill
# 0.73 (the lower half sits in shadow), so white gets its own shape gates: a
# compact, well-filled blob rather than a strict circle.
WHITE_ROUND_MIN = 0.45
WHITE_FILL_MIN = 0.60
# Yellow gets the SAME shape gates as white: on the offline renderer a yellow
# ball's blob measures roundness 0.65..0.81 and fill 0.55..0.72, i.e. in the
# same band as the white ball, so the shared ROUND_MIN/FILL_MIN would reject a
# third of its frames for no reason. Its separability lives in B, not in L.
YELLOW_ROUND_MIN = 0.45
# Yellow's fill floor is tighter than white's: a rendered yellow ball measures
# 0.79..0.81 and the one false positive the wide yellow mask found in the empty
# bench scene measures 0.60 (8x6, 29 px), so 0.72 sits in the measured gap.
YELLOW_FILL_MIN = 0.72
YELLOW_CONTRAST_MIN = 18.0     # -  | chroma distance (dA,dB) from the frame mean
YELLOW_L_MARGIN = -14          # L floor relative to the frame median
YELLOW_L_FLOOR = 25
YELLOW_L_CEIL = 70
# Low-cost adaptation limits. Exposure changes slowly with hysteresis.
EXPOSURE_MIN_US = 8000
EXPOSURE_MAX_US = 40000
EXPOSURE_TARGET_MEDIAN = 48
EXPOSURE_HYSTERESIS = 5
EXPOSURE_STEP_US = 1000
EXPOSURE_UPDATE_FRAMES = 8
ORANGE_BG_MARGIN = 4
WHITE_BG_MARGIN = 5
KP = 0.035
KI = 0.0004
KD = 0.018
ERR_DEADZONE = 18
# Detection gates are this driver's own values, deliberately NOT inherited
# from vision_config: those were measured for the legacy detector on a large,
# well-lit ball, and TRACK_ROUNDNESS_MIN = 0.72 is fatal here -- the ball at
# 16~20 px measures only 0.61~0.74, so most frames were rejected and a lock
# could never be confirmed (measured 2026-12-01 on the orange ball).
# Measured on the real orange ball 2026-12-01: area 300..354 px, roundness
# 0.85..0.93, fill 0.74..0.75, aspect 1.05..1.20. The junk measured: roundness
# 0.24..0.58, fill 0.31..0.47. The gates below sit in that gap with margin at
# both ends, so a real ball is never at the edge of being rejected.
MIN_PIXELS = 15               # px | find_blobs pixels_threshold
MIN_AREA = 25                 # px | below this it is speckle (ball >= 25 px to 2.6 m)
MAX_AREA = 4000               # px | above this it is furniture/background
ROUND_MIN = 0.62              # -  | ball 0.85+, junk <= 0.58
# 2026-12-11 CIRCULARITY WEIGHT. Roundness is no longer only a yes/no gate:
# A candidate's roundness also WEIGHTS its score and its acquisition distance.
ROUND_REF = 0.88              # -  | roundness at which the weight saturates to 1
ROUND_FLOOR = 0.30            # -  | weight at the roundness gate itself, not 0
ACQ_ROUND_PENALTY = 0.50      # -  | acquisition: d_eff = d * (1 + p * (1 - circ))
ASPECT_MAX = 1.6              # -  | reject long thin blobs
# White and yellow may go down to the find_blobs floor, because in QVGA a
# 2.5 m ball is only 17 px and the orange-tuned MIN_AREA = 25 caps the usable
# range at 2.09 m. The shape, fill and background gates below do the real work
# at that size; the orange gate is left at the value measured on the orange
# ball (300..354 px at 1.2 m) and is NOT lowered.
MIN_AREA_FINE = 15            # px | white/yellow area floor = MIN_PIXELS
# Dark-side candidates may be only a FRAGMENT of the ball: at the far end of the
# band a 40 mm ball is ~4.7 px across, so its shadowed half is ~8..12 px. Gating
# that at 15 would blind the driver exactly where the range spec needs it
# (measured 2026-12-06 by the lead: the 2.00 m ball is 5.9 px across and its
# dark band survives only a pixel-level scan). The three votes in
# dark_side_ok() plus the shape and size gates keep speckle out, not this floor.
MIN_AREA_DARK = 8             # px | dark-side-only area floor
# --- Ground-plane range model (mount 2026-12-06, user-confirmed) ------------
# Camera geometry: lens centre 500 mm above the ground, tilted DOWN 19.89 deg.
# TILT HISTORY, because three brackets and three guesses have been on this car:
#   * 2026-11-23  346 mm / 4.88 deg  -> V_HORIZON 189.6   (SUPERSEDED)
#   * 2026-12-06  500 mm / 12 deg    -> V_HORIZON 114.59  (the 12 deg reading was
#     wrong by ~8 deg; superseded the same day)
#   * 2026-12-06  500 mm / 19.7 deg  -> V_HORIZON 28.4    (ONE tape point)
#   * 2026-12-06  500 mm / 19.89 deg -> V_HORIZON 26.5 / 13.3   (two tape pts)
#   * 2026-12-06  500 mm / 19.86 deg -> V_HORIZON 26.89 / 13.44  FINAL, three
#     tape points. Ball centre measured at 1.20 m -> row 129.8, 1.60 m -> row
#     104.0 and 2.00 m -> row 87.0 (QVGA contour centre = midpoint of the lit cap
#     and the dark band). Least squares on the single parameter of the exact
#     model gives 19.86 deg with residuals +0.20 / -0.29 / +0.10 px, rms 0.21 px
#     (2..6 mm on the ground). LEAVE-ONE-OUT, i.e. fit on two points and predict
#     the third, gives +0.30 / -0.45 / +0.15 px, so the model is independently
#     validated rather than fitted. 19.86 and 19.89 differ by 0.14 px and <10 mm
#     at 2.5 m; this is the final value the lead published. h = 500 mm and
#     F = 590 px are pinned, so a future point only moves V_HORIZON/TILT_TAN.
# The horizon row follows from height and tilt alone:
#   V_HORIZON_PX (VGA)  = 240 - F_Y_PX    * tan(19.89 deg) = 240 - 213.5 = 26.5
#   V_HORIZON_QVGA_PX   = V_CENTRE_QVGA - F_Y_QVGA_PX * tan(19.89 deg)
#                       = 120 - 295 * 0.361987               =  13.3
# The lead's row table (239->535, 150->1000, 130->1200, 87->2000, 73->2500 mm)
# reproduces from THIS model to within 1%, so exact and tape now agree - unlike
# the earlier tables, which were the paraxial form and 13..16% high.

# F_Y_PX stays 590 (VGA) / 295 (QVGA): the QVGA conversion is EXACT because
# F_Y and the row index both scale by 1/2.
#
# The range itself is the exact perspective projection of a tilted camera:
#   d = h (F cos t - u sin t) / (u cos t + F sin t),  u = cy - V_CENTRE_QVGA
# Dividing through by cos t gives the form used here, which needs only tan t:
#   d = h (F - u tan t) / (u + F tan t)          h = CAM_HEIGHT_MM - BALL_RADIUS_MM
# vision_config.row_to_range_mm() and README both use the paraxial form
#   d = h F / (u + F tan t)
# which drops the (1 + tan(beta) tan t) factor. On the OLD 346 mm mount that
# factor was ~1.02, i.e. a 2% error nobody would notice; with 500 mm and 12 deg
# it reaches 1.13, so the paraxial form reads 5.7% high at 1.0 m and 8.6% high
# at the bottom row (712 mm real vs 779 mm paraxial). The choice is therefore
# explicit and BOTH values are printed at start-up by print_range_check().
RANGE_MODEL_EXACT = True
CAM_HEIGHT_MM = 500.0
BALL_RADIUS_MM = 20.0        # CONFIRMED 2026-12-06: the ball measures 9..10 px
                             # across at 1.20 m, i.e. a 40 mm ball (the earlier
                             # "~75 mm" guess from pixel size was wrong)
F_Y_PX = 590.0
V_HORIZON_PX = 26.89
F_Y_QVGA_PX = 295.0
V_HORIZON_QVGA_PX = 13.44
V_CENTRE_QVGA = 120.0
TILT_TAN = 0.3612055         # tan(19.86 deg) from the three-point fit; the
                             # horizon derived from it is V_HORIZON_QVGA_PX, and
                             # (120-13.44)/295 differs from it by 4e-5 (0.004 px)
# Rows probed by the start-up table: the lead's 2026-12-06 three-point row table
# (239, 220, 197, 178, 150, 130, 109, 104, 87, 73) plus the 3 m row 64.
CAL_ROWS_QVGA = (64, 73, 87, 104, 109, 130, 150, 178, 197, 220, 239)
# CALIBRATION STATUS: three tape points (1.20 m -> row 129.8, 1.60 m -> row
# 104.0, 2.00 m -> row 87.0) fitted with h = 500 mm and F = 295 px pinned, rms
# 0.21 px, plus a leave-one-out check at every point. This is the first range
# model on this car that is validated point by point, and RANGE_CALIBRATED in
# vision_config.py is True on the strength of it, so the start-up print says
# CALIBRATED and names the points instead of warning.
TILT_DEG = 19.86
# SUPERSEDED 2026-12-06. Recorded only so the old bracket stays traceable; it
# is never loaded into the model again. (d_true_mm, measured cy in VGA) with
# CAM_HEIGHT_MM 346.0 / tilt 4.88 deg / V_HORIZON_PX 189.6.
CAL_TABLE_VGA_SUPERSEDED = (
    (1200.0, 352.0), (1200.0, 349.0), (1300.0, 337.0), (1400.0, 327.0),
    (1500.0, 319.8), (1600.0, 309.1), (1700.0, 302.5), (1800.0, 296.1),
    (1900.0, 290.0), (2000.0, 285.0),
)
# Usable band. The old 1.0 m floor came from the 346 mm / 189.6 geometry, where
# the roller brush was believed to occlude the ball below VGA row ~380. On the
# 500 mm / 19.7 deg mount that reasoning is void: the brush top (281 mm above
# the ground, 200 mm in front of the lens) projects to
#   u = F tan(atan((500-281)/200) - 19.7 deg) = 295 * tan(27.9 deg) = 156 px
# i.e. VGA row ~552 / QVGA row 276 -- still below the 239-row frame, so the
# brush is NOT in the picture and the near end is simply the bottom of the
# frame. The lead's 2026-12-06 table puts row 239 at 625 mm (paraxial form);
# the exact model in this file puts the same row at ~540 mm, so 620 mm is the
# frame. The two-point model puts the BOTTOM row 239 at 535 mm, and the ball
# must be inside the picture to be seen, so the band floor is simply that row.
RANGE_MIN_MM = 535.0         # mm | frame's bottom edge; no brush blind zone
RANGE_MAX_MM = 2500.0        # a 2.5 m ball is ~4.7 px wide / ~18 px area, i.e.
                             # MIN_AREA_FINE 15 is still below the real disc;
                             # keep an eye on it, that is the hard end of range
# Background-patch rejection. Applied ONLY while acquiring (see bg_flags):
# while locked the colour gate plus the prediction gate already do this job,
# and a hard border rule would then drop a ball that is leaving the frame.
BG_BORDER_PX = 3             # px | a ball on the ground never touches the edge
BG_FILL_MAX = 0.88           # -  | a disc fills at most pi/4 = 0.785 of its box
# ...but only for a box big enough for that statement to mean anything. A real
# ball inside the usable band is 5..11 px wide (r = F_Y*20/d), and the mask
# keeps only its bright CORE, so the core fills its own box more than a full
# disc would: the genuine yellow ball at 1.2 m measured fill 0.89, i.e. the
# unguarded rule rejected a real ball. Rule applies only when min(w,h) >= this.
BG_FILL_MIN_PX = 12          # px | below this size the fill cap is not applied
BG_BBOX_FRAC = 0.45          # -  | a box this wide is a wall/table patch
# The decisive size rule: a blob's apparent radius must match the radius the
# ground-plane model predicts for a 40 mm ball AT ITS OWN RANGE,
# r_model = F_Y_QVGA * BALL_RADIUS_MM / d_mm. A bright wall or table patch
# claims a short range from its low row but is far wider than a ball can be at
# that range, which no amount of shape tuning can express. Measured ratios
# (blob radius / model radius): 1.05 on the real 1.2 m calibration frame
# (blob 10x11 at d 1185); 1.23 on the real white-ball frame (fragment 8x6 at
# d 2076); 3.32 on the bright table patch that the driver used to select
# (39x35 at d 1060) -> rejected; 5.2 on the rendered background rectangles.
# SIZE_MAX lowered 2.2 -> 1.6 on 2026-12-06 after the REAL mount frame
# (new_mount_frame.jpg, 320x240, no ball in it) produced a fully gate-passing
# candidate: a white 28x19 ladder-tread edge at row 213, d 842 mm, ratio 1.68.
# The frame was inspected pixel by pixel before tightening - it is the step
# ladder, not a ball - and the tightening was re-measured over all 41 real
# captures + the distance ladder: it removes that false positive AND the
# openmv_seen.jpg one (white 28x? at d 840, ratio > 1.6), and on
# openmv_white_scene.jpg it switches acquisition from a 17x11 patch to the
# ACTUAL annotated ball (196,141) at d 1663, while the real 1.2 m ball, the real
# white ball in openmv_lock_view.jpg and every ladder point are unchanged.
# The widest ratio measured on a REAL ball is 1.38 (rendered orange at 2.5 m,
# where a 2.4 px blob is quantisation-dominated): 1.6 leaves 16% headroom on it.
# If a real ball is ever rejected for SIZE, this line and that measurement are
# the first things to re-check.
SIZE_MIN = 0.5               # - | lower bound on blob radius / model radius
SIZE_MAX = 1.6               # - | upper bound (real balls measured 0.83..1.38)
# Bearing steering while locked.
# TURN_DEADZONE_PX: 2026-12-07 - was 20, widened to 80 after a live field run
# proved the cost of the old value.  A mecanum car turns in place only by
# skidding its rollers sideways, which needs far more torque than driving; with
# dx=+23 px the driver's FIRST motion command was $YZ! (turn right) and the car
# visibly did not move at all - while $QJ! (forward) had just driven it in the
# bare move_test.  The acceptance only needs 'see the ball -> drive -> stop 1 s
# after losing it', so the ball must be really far off-centre (frame edge) before
# a spin is worth risking.
# 2026-12-21 (5): doubled 32.0 -> 64.0 px (cx in [96, 224], middle 40% of
# frame, +/-12.2 deg, total 24.4 deg), paired with continuous low-speed turning (+/-150).
TURN_DEADZONE_PX = 64.0      # px | |cx - 160| inside this drives straight
# FOLLOW-UP (not needed for acceptance): drive forward and only interrupt with
# SHORT spin pulses, instead of turning in place for as long as the error lasts.
LOOP_MS = 80                # kept for reference; the send gate is KEEPALIVE_MS below
KEEPALIVE_MS = 1000         # a LATCHING command is re-sent this slowly, not every loop
# --- 2026-12-07 instrumentation and default-OFF safety switches -------------
# (b) one log line per command CHANGE, printed by send_cmd(), see there.
# (d) ALIVE_MS: serial heartbeat for the new mainboard deadman. 0 = OFF, and it
#     MUST stay 0 until a firmware build that knows $ALIVE! is on the car: the
#     2026-12-06 firmware has NO $ALIVE! branch at all (checked in USER/z_main.c),
#     so a non-zero value here would be a no-op today plus one extra UART frame
#     every ALIVE_MS.  The heartbeat is a SEPARATE command from the motion
#     commands, so it does not touch the KEEPALIVE_MS = 1000 re-send rule.
ALIVE_MS = 0                # ms | 0 = OFF; else send $ALIVE! every ALIVE_MS
# (e) TURN_ESCAPE_MS: a mecanum car turns in place by SKIDDING its rollers
#     sideways, which needs far more torque than driving, so a long in-place
#     turn can stall instead of turning (2026-12-07 live run: $YZ! at dx = +23
#     px left the car visibly where it was).  0 = OFF.  Non-zero: once the SAME
#     turning command has been held for this long while |dx| has NOT got
#     smaller, send TURN_ESCAPE_FWD_MS of $QJ! and then resume normal steering
#     (see steer_escape()).  OFF now on purpose: single-variable discipline, the
#     next field run must test the KEEPALIVE_MS fix alone.
TURN_ESCAPE_MS = 0          # ms | 0 = OFF; else escape a stalled turn after this
TURN_ESCAPE_FWD_MS = 600    # ms | forced $QJ! pulse that ends an escaped turn
# (c) $WAKE! once at start-up.  z_main.c 499-502 ($WAKE!) and 523-526 ($TZ!)
#     have the same body - ai_mode = 0; car_run(0,0,0,0); beep_on_times(1,100);
#     - so $WAKE! carries no side effect that the $TZ! sent just above it in
#     main() does not already have: the only extra observable is one more 100 ms
#     beep.  Set False to drop it; that is the whole rollback for (c).
WAKE_ON_START = True
LED_BLINK_MS = 250
WEAK_MODE = True
# No detection for this long while locked -> send $TZ! and stop (requirement:
# 1.0 s; at ~6 fps that is about 6 missed frames).
# ---- 2026-12-14: the stop command, the pickup window and pulse-limited turns --
# MEASURED on this car (battery OFF, USB only, OpenMV UART3 + a passive tap on the
# COM9 debug port, twice per run, and once as the very first command after a
# mainboard reset):  $TZ! puts NOTHING on the bus (0 bytes), while $WAKE! puts the
# 62-byte neutral frame on it every single time, repeats included.
#   src/z_usart.c:404 zx_uart_send_str() writes one string to USART3 AND USART1 -
#   and the wheel bus IS the USART3 line the OpenMV shares - so a frame the camera
#   can read is a frame the four wheels were given.  No frame => NO STOP.
# The flashed image is the vendor Carbot-32.hex (no $WDG:/$ALIVE! strings, no
# source in this repo), so the project trees' claim that $TZ! and $WAKE! have the
# same body does NOT hold on this board.  Every stop below therefore sends
# STOP_CMD, and the pulse turn depends on it: a pulse you cannot stop is not a
# pulse.  (The 2026-12-14 spin sweep on this car: pulses stop cleanly, no drift.)
STOP_CMD = '$WAKE!'            # the only stop this firmware actually emits
# 1500 ms without the locked ball -> the ball has been taken by the impeller and
# the round is over.  During the window the lock is held and NOTHING else may be
# acquired (gate_filter restricts to lock_colour, the coast search keeps the
# background rules strict): the car must never stop or turn away because some
# other blob appeared.  Operator requirement 2026-12-14.
# 2026-12-21 (5): operator widened post-loss pickup margin to 2000 ms (2.0 s)
# with continuous low-speed turning (TURN_SETTLE_MS = 0, +/-150 speed).
STOP_AFTER_LOST_MS = 2000
TURN_PULSE_MS = 100
TURN_SETTLE_MS = 0
# Search spin (no lockable ball anywhere in the frame): same pulse idea, one
# direction only, with a settle long enough for the camera to collect
# STABLE_HITS=3 clean stationary frames (1000 ms).
# 2026-12-16 (2): SEARCH_PULSE_MS 220 -> 500 ms.  Measured ground spin rate in
# move_test.py (12x1500 ms, 360 deg during pulse #9) is ~28.2 deg/s: 220 ms was
# only ~3..6 deg and could stall against mecanum roller static friction, while
# 500 ms is ~14 deg (well inside the 57 deg horizontal FOV) and reliably breaks
# static friction.  STARTUP_HOLD_MS holds STOP_CMD right after boot so a ball
# already in view finishes STABLE_HITS=3 without a frame-1 blind spin.
# 2026-12-19: continuous search spin (SEARCH_SETTLE_MS=0, SEARCH_CONTINUOUS=True)
# per operator tuning.  When no valid ball is in view, the car rotates smoothly
# without stop-start pulses; as soon as a valid candidate enters view, weak_run
# brakes immediately (SPOT) so STABLE_HITS=3 completes cleanly without spinning
# past the ball at 2x speed (~56 deg/s).
SEARCH_CMD = '$ZZ!'            # counter-clockwise search sweep
SEARCH_PULSE_MS = 500
SEARCH_SETTLE_MS = 0
SEARCH_CONTINUOUS = True
STARTUP_HOLD_MS = 500
# After the pickup stop, hold still for this long (a live candidate seen here can
# still re-arm the run through WEAK_RESUME) and then start the NEXT ROUND: back
# to hunting, which means back to the slow search spin.
PICKUP_PAUSE_MS = 300
# 2026-12-21 ENCODER CLOSED-LOOP DISTANCE PICKUP ($FWD:<mm>! -> $DONE:...).
# STM32 car_vision_encoder_20261221.hex drives the exact wheel-encoder distance
# (80 mm wheel diam, 4000 counts/rev) from the ground point directly beneath
# the OpenMV lens to the ball (ENC_PICKUP_OFFSET_MM = 0.0 per operator).
# Flip USE_ENCODER_FWD = False for instant 1-line rollback to blind 1500 ms coast.
USE_ENCODER_FWD = False
ENC_HANDOFF_MM = 680.0         # mm | aligned locked ball <= this triggers $FWD:<mm>!
ENC_COAST_HANDOFF_MM = 850.0   # mm | aligned ball exiting bottom edge during coast
ENC_COAST_TRIGGER_MS = 250     # ms | coast gap before bottom-exit handoff fires
ENC_COAST_SPEED_MM_S = 0.45    # mm/ms | rough speed subtract during brief coast gap
ENC_PICKUP_OFFSET_MM = 0.0     # mm | 0 = drive exact lens-to-ball ground distance
ENC_FWD_MIN_MM = 120           # mm | minimum encoder handoff distance
ENC_FWD_MAX_MM = 1200          # mm | maximum encoder handoff distance
ENC_START_RETRY_MS = 250       # ms | resend $FWD once if $FWD:START ack missed
ENC_WAIT_BASE_MS = 3000        # ms | outer OpenMV safety timeout base
ENC_WAIT_MS_PER_MM = 8         # ms/mm | outer OpenMV timeout slope (> STM32 timeout)
PULSE = {'dir': None, 't0': 0}   # duty-cycle state, owned by duty_command()
# ...but the lock itself is HELD across short gaps: for the first 600 ms the
# search runs on the velocity prediction with a slowly widening gate, so a
# single dropped frame (160 ms) can never stop the car.
LOCK_COAST_MS = 600
WEAK_X_MIN = 320.0 / 3.0
WEAK_X_MAX = 320.0 * 2.0 / 3.0
WEAK_Y_MIN = 240.0 / 3.0
WEAK_Y_MAX = 240.0 * 2.0 / 3.0
# Acquisition region. The middle ninth was only a temporary first-test setting.
# With this False any accepted candidate in the frame can be locked, nearest
# first: the score already prefers larger area, lower cy and larger radius.
WEAK_ACQUIRE_ZONE_ONLY = False
# A candidate is drawn yellow first and only becomes a lock (red box) after it
# has been seen continuously for this long, so a one-frame glint cannot lock.
# 2026-12-11: 1000 -> 300 ms.  This is NOT a relaxation of the noise rule, it is
# the OTHER HALF of the continuity gate added below: persistence in TIME is now
# backed by a residual bound on MOTION, which rejects junk on physics instead of
# on patience.  Keeping both at full strength paid twice for the same thing and
# made locking take about 1.5 s.
WEAK_CONFIRM_MS = 300
WEAK_CONFIRM_TOL = 40.0       # px | candidate must stay inside this box while confirming
# Temporal filter. A blob that flickers on and off in the image is noise, not a
# ball, so a candidate must survive STABLE_HITS frames in a row before it is
# even shown as a yellow box -- it never becomes a lock candidate. A single
# dropped frame does not break the streak (STABLE_GRACE).
# 2026-12-11: 5 -> 3.  See the continuity block below: with a motion gate in
# place, three frames of a POSSIBLE trajectory is stronger evidence than the old
# five frames of "within 40 px of the last position", which a flickering patch
# could satisfy while walking right across the frame.
STABLE_HITS = 3                # frames | consecutive detections required
STABLE_GRACE = 1               # frames | missed frames tolerated in a streak
# ---- 2026-12-11 CONTINUITY: an alpha-beta tracker, not a proximity counter ----
# A real ball's image position is a CONTINUOUS function of time: between two
# frames it can only move by an amount the geometry allows.  NOTHING in the old
# rule used that.  Association was "nearest candidate within a flat 40 px of the
# track's LAST position", and the track then TELEPORTED to that position, so a
# flickering patch 39 px away kept the streak alive and five of those was a
# random walk across the frame - exactly the jumping box seen in the IDE.
# Now every track carries its own velocity, is matched against its PREDICTED next
# position, and is dropped when the residual is impossible, so a candidate that
# cannot move smoothly never accumulates a streak at all.  That is also why the
# confirmation window above can be short: the gate rejects on physics, not on
# patience.  (STABLE_TOL is gone - it WAS that flat 40 px; TRACK_GATE_PX
# replaces it.)
TRACK_ALPHA = 0.55             # none | 0..1 | position gain applied to the residual
TRACK_BETA = 0.30              # none | 0..1 | velocity gain applied to the residual
TRACK_GATE_PX = 22.0           # px | max residual from the PREDICTED position
TRACK_GATE_GROW_PX = 7.0       # px | extra residual allowed per frame a track was missing
TRACK_VMAX_PX = 45.0           # px/frame | cap on a track's own velocity
# The 1.0 s loss stop used to latch for good, which makes bench testing look
# like 'nothing ever locks'. With this True the stop clears itself once a
# candidate that is STABLE and CLEAN by the background rules is seen for
# WEAK_RESUME_CONFIRM frames in a row, so a wall patch cannot restart the car.
WEAK_RESUME = True
WEAK_RESUME_CONFIRM = 2
# Lock retention (dynamic stability). The lock survives up to LOCK_COAST_MS
# without a single detection, coasting on a velocity prediction so the search
# gate follows where the ball should be; only after that does the search widen.
# Chosen by SWEEP, not by feel: pc/verify_continuity.py scenario 5 drives a
# bursty 3-frame centroid bias through this filter and tabulates peak
# frame-to-frame jump against steady-state lag.  alpha 0.45 gives the SMALLEST
# peak jump (3.35 px, against 7.00 px for the old hard set lock_cx = nx) at a
# 0.60 px lag - less than half the old lag.  Going lower (0.30) does not smooth
# any better and only costs transient response.
LOCK_ALPHA = 0.45               # none | 0..1 | position gain on the residual
LOCK_BETA = 0.30                # none | 0..1 | velocity gain on the residual
LOCK_VEL_MAX_PX = 40.0          # px | clamp on per-frame image velocity
LOCK_GATE_BASE_PX = 26.0        # px | smallest search radius around the prediction
LOCK_GATE_SCALE = 3.0           # none | radius multiplier, as in PRED_GATE_SCALE
LOCK_GATE_GROW_PX_S = 45.0      # px/s | the gate widens this fast while the ball is gone
LOCK_GATE_MAX_PX = 150.0        # px | cap on the widened gate
SCAN_ROI_MARGIN_PX = 8.0       # px | slack added to the gate when the gate IS the
                               #      find_blobs search window (see scan_roi in
                               #      weak_run), so a prediction a few px out
                               #      still has the ball inside the scanned rect
COAST_FRAMES = 3
CONFIRM_FRAMES = 3
# Prediction/lock tuning (pixel units, low-cost arithmetic).
PRED_GATE_MIN = 24.0
PRED_GATE_SCALE = 3.0
RELOCK_MISSES = 5
FILL_MIN = 0.50               # -  | ball 0.74+, junk <= 0.47
FILL_MAX = 1.05


DRAW_WARNED = {}

# Diagnostic counters (mutable cells, so no helper needs a 'global' line).
FIELD_ODD = [0]        # numeric fields that came back non-scalar
SCAN_ERR = [0]         # frames whose blob scan threw and had to be skipped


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


def clip_scan_roi(cx, cy, r):
    # Integer rect covering a circle, clipped to the frame.  find_blobs needs a
    # NON-EMPTY rect, so a gate that has drifted entirely off the frame collapses
    # to a 1x1 probe instead of a zero-width rect (which raises).
    x0 = int(cx - r); y0 = int(cy - r)
    x1 = int(cx + r) + 1; y1 = int(cy + r) + 1
    if x0 < 0: x0 = 0
    if y0 < 0: y0 = 0
    if x1 > FRAME_W: x1 = FRAME_W
    if y1 > FRAME_H: y1 = FRAME_H
    if x1 <= x0: x0 = min(x0, FRAME_W - 1); x1 = x0 + 1
    if y1 <= y0: y0 = min(y0, FRAME_H - 1); y1 = y0 + 1
    return (x0, y0, x1 - x0, y1 - y0)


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


def gate_filter(cands, pred_x=None, pred_y=None, only=None, gate_r=None):
    # only   : restrict the search to one colour name (lock continuity).
    # gate_r : override the gate radius (the caller grows it while coasting).
    out = []
    for item in cands:
        b = item[1]
        if only is not None and item[2] != only:
            continue
        if pred_x is not None and pred_y is not None:
            dx = float(val(b, "cx", 0)) - pred_x
            dy = float(val(b, "cy", 0)) - pred_y
            radius = max(2.0, min(float(val(b, "w", 0)), float(val(b, "h", 0))) * 0.5)
            use_r = gate_r if gate_r is not None else max(PRED_GATE_MIN, radius * PRED_GATE_SCALE)
            if dx * dx + dy * dy > use_r * use_r:
                continue
        out.append(item)
    return out


def pick_best(cands):
    best = None
    for item in cands:
        if best is None or item[0] > best[0]:
            best = item
    return best


def best_ball(img, pred_x=None, pred_y=None, gate=False, colours=None,
              only=None, gate_r=None):
    # Convenience wrapper: scan once, then apply the optional motion gate.
    cands = list(iter_gated_blobs(img, colours))
    if gate or only is not None or gate_r is not None:
        cands = gate_filter(cands, pred_x, pred_y, only, gate_r)
    return pick_best(cands)


def same_target(blob, cx, cy, area):
    # Generous gate keeps ordinary blob jitter from looking like a new ball.
    bx = float(val(blob, 'cx', 0)); by = float(val(blob, 'cy', 0))
    br = max(2.0, min(float(val(blob, 'w', 0)), float(val(blob, 'h', 0))) * 0.5)
    limit = max(18.0, br * 2.5)
    return (bx - cx) * (bx - cx) + (by - cy) * (by - cy) <= limit * limit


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


def clampf(x, lo, hi):
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x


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


def row_of_range(d_mm):
    # Inverse of range_mm() for the exact model: used to place a ball in the
    # offline harness and to print the usable band's row limits.
    if d_mm <= 0.0:
        return -1.0
    h = CAM_HEIGHT_MM - BALL_RADIUS_MM
    return V_CENTRE_QVGA + F_Y_QVGA_PX * (h - d_mm * TILT_TAN) / (d_mm + h * TILT_TAN)


def range_mm_paraxial(cy):
    # The legacy form (h F / (u + F tan t)), kept only as the cross-check that
    # print_range_check() prints next to the exact value. Not used for gating.
    u = float(cy) - V_CENTRE_QVGA
    den = u + F_Y_QVGA_PX * TILT_TAN
    if den <= 0.5:
        return -1.0
    return (CAM_HEIGHT_MM - BALL_RADIUS_MM) * F_Y_QVGA_PX / den


def print_range_check():
    # No residual can be printed any more: the 2026-11-23 ten-point sweep was
    # taken with the OLD bracket (346 mm / V_HORIZON 189.6) and is SUPERSEDED,
    # so scoring the new model against it would be misleading. Instead print the
    # new model's own row table -- exact and paraxial side by side, because the
    # difference is the thing a reader must judge -- and mark it UNCALIBRATED:
    # no field sweep exists on this mount yet, and the final authority is a
    # three-point fit with h = 500 mm and F = 590 px pinned.
    print('RANGE model mount 2026-12-06 (tape-calibrated): h=%.0f mm ball_r=%.0f '
          'tilt=%.2f deg (tan %.6f) F_Y=%.0f VGA / %.0f QVGA; horizon %.2f VGA '
          '/ %.2f QVGA'
          % (CAM_HEIGHT_MM, BALL_RADIUS_MM, TILT_DEG, TILT_TAN, F_Y_PX,
             F_Y_QVGA_PX, V_HORIZON_PX, V_HORIZON_QVGA_PX))
    if bool(getattr(cfg, 'RANGE_CALIBRATED', False)):
        print('RANGE CALIBRATED: three tape points (1.20 m -> row 129.8, 1.60 m '
              '-> row 104.0, 2.00 m -> row 87.0 QVGA) fitted with h=500 and F=295 '
              'pinned; rms 0.21 px, leave-one-out <= 0.45 px. '
              'CAL_TABLE_VGA_SUPERSEDED (2026-11-23, 346 mm bracket) is NOT used; '
              'the rows below are this model.')
    else:
        print('RANGE UNCALIBRATED: RANGE_CALIBRATED is False, CAL_TABLE_VGA_SUPERSEDED '
              '(2026-11-23, 346 mm bracket) is NOT used; rows below are the model.')
    worst = 0.0
    for cy in CAL_ROWS_QVGA:
        d_ex = range_mm(cy)
        d_px = range_mm_paraxial(cy)
        if d_ex > 0.0:
            diff = 100.0 * (d_px - d_ex) / d_ex
            if diff > worst:
                worst = diff
            print('RANGE cy_qvga=%3d exact=%5d mm paraxial=%5d mm diff=%+.1f%%'
                  % (cy, int(d_ex), int(d_px), diff))
        else:
            print('RANGE cy_qvga=%3d exact=  n/a  paraxial=%5d mm (no ground solution)'
                  % (cy, int(d_px)))
    print('RANGE band %.0f..%.0f mm covers rows %.1f..%.1f (QVGA); the paraxial form is '
          'up to %.1f%% high inside that band'
          % (RANGE_MIN_MM, RANGE_MAX_MM, row_of_range(RANGE_MIN_MM),
             row_of_range(RANGE_MAX_MM), worst))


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


def retention_ok(item):
    # 2026-12-16: retention-phase range & size-band re-check (README 3.3).
    # Acquisition enforces bg_ok (all 5 rules), which vetoes a ball touching the
    # frame edge as it leaves the view.  During lock retention we exempt ONLY
    # border_touch (and edge clipping that shrinks ratio below SIZE_MIN), while
    # still rejecting out-of-band range (e.g. d=3873 mm > RANGE_MAX_MM), huge
    # patches, and oversized blobs (ratio > smax) that would outscore the ball.
    if len(item) <= 3 or len(item[3]) < 2:
        return False
    d_mm = float(item[3][0])
    if d_mm <= 0.0 or d_mm < RANGE_MIN_MM or d_mm > RANGE_MAX_MM:
        return False
    if item[3][1]:
        return True
    b = item[1]
    w = int(val(b, "w", 0)); h = int(val(b, "h", 0))
    if w <= 0 or h <= 0:
        return False
    if w > BG_BBOX_FRAC * FRAME_W or h > BG_BBOX_FRAC * FRAME_H:
        return False
    if not border_touch(b, w, h):
        return False
    r_model = F_Y_QVGA_PX * BALL_RADIUS_MM / d_mm
    ratio = (0.25 * float(w + h)) / r_model
    smax = SIZE_MAX_DARK if item[2] == "white" else SIZE_MAX
    return ratio <= smax


COLOUR_NAMES = ("white", "yellow", "orange")


def colour_counts(cands):
    # Accepted (gated) candidates per colour, in COLOUR_NAMES order.
    n = [0, 0, 0]
    for item in cands:
        for i in range(3):
            if item[2] == COLOUR_NAMES[i]:
                n[i] = n[i] + 1
                break
    return n


def steer_command(dx):
    # Bearing-only steering while locked. dx = cx - FRAME_W/2, so positive
    # means the ball sits to the RIGHT of the image centre and the car turns
    # right ($YZ!); negative turns left ($ZZ!); the dead zone drives straight.
    if dx < -TURN_DEADZONE_PX:
        return '$ZZ!'
    if dx > TURN_DEADZONE_PX:
        return '$YZ!'
    return '$QJ!'


def duty_command(cmd, now, pulse_ms=TURN_PULSE_MS, settle_ms=TURN_SETTLE_MS):
    # 2026-12-14 PULSE-LIMITED TURNING.  The mainboard latches motion at a fixed
    # speed and its move commands carry no parameters, so the car cannot be told
    # to turn slowly.  The only knob left is HOW LONG it is allowed to turn: this
    # duty-cycles a turn command into pulse_ms of turning + settle_ms of STOP_CMD.
    # That caps the rotation rate AND keeps one pulse smaller than the bearing
    # dead zone, so the controller cannot hunt past the ball.  It leans on
    # STOP_CMD being a stop that actually WORKS (see the 2026-12-14 block above):
    # a pulse you cannot stop is not a pulse.
    #   - '$QJ!' (straight) and STOP_CMD pass through untouched and reset the
    #     cycle, so driving at the ball is never interrupted.
    #   - a fresh direction always starts a fresh pulse.
    if cmd == '$QJ!' or cmd == STOP_CMD:
        PULSE['dir'] = None
        return cmd
    if settle_ms <= 0:
        PULSE['dir'] = cmd
        PULSE['t0'] = now
        return cmd
    if (PULSE['dir'] != cmd
            or time.ticks_diff(now, PULSE['t0']) >= (pulse_ms + settle_ms)):
        PULSE['dir'] = cmd
        PULSE['t0'] = now
        return cmd
    if time.ticks_diff(now, PULSE['t0']) < pulse_ms:
        return cmd
    return STOP_CMD


def cand_circ(item):
    # Circularity weight of a candidate, 1.0 when it cannot be read. Cheap and
    # total: callers must never fail on a short or legacy info tuple.
    try:
        if len(item) > 3 and len(item[3]) > 2:
            return float(item[3][2])
    except Exception:
        pass
    return 1.0


def pick_nearest(cands, acquire=True):
    # NEAREST-FIRST acquisition: the smallest ground-plane range, tie-broken by
    # the old area/row score. During acquisition the background-patch verdict is
    # honoured; during retention the caller has already restricted the search to
    # the locked colour and to a small prediction gate.
    best = None
    best_d = 0.0
    for item in cands:
        if len(item) > 3:
            d_mm = float(item[3][0])
            if d_mm <= 0.0:
                continue
            if acquire and not item[3][1]:
                continue
            if acquire:
                # NEAREST still decides, but a blob that barely passes its
                # roundness gate counts as farther away.
                d_mm = d_mm * (1.0 + ACQ_ROUND_PENALTY * (1.0 - cand_circ(item)))
        else:
            d_mm = range_mm(float(val(item[1], 'cy', 0)))
            if d_mm <= 0.0:
                continue
        if best is None or d_mm < best_d:
            best = item
            best_d = d_mm
        elif d_mm == best_d and item[0] > best[0]:
            best = item
    return best


def draw_failed(what, exc):
    # Never fail silently: a rejected draw call here once hid the whole lock
    # overlay, so the lock looked like it never happened (2026-12-01).
    if what not in DRAW_WARNED:
        DRAW_WARNED[what] = 1
        print('DRAW_FAIL %s: %s' % (what, exc))


def draw_lock_overlay(img, cx, cy, radius):
    # Red box + green circle at the held lock position. Works for a live blob and
    # for the coasted prediction, so the overlay keeps showing the lock through a
    # short occlusion instead of vanishing with the blob.
    # NOTE: this firmware wants a single coordinate tuple per shape; passing
    # separate ints raises "object 'int' isn't a tuple or list".
    try:
        side = int(max(4.0, 2.0 * radius))
        img.draw_rectangle((int(cx - side * 0.5), int(cy - side * 0.5), side, side),
                           color=(255, 0, 0), thickness=2)
    except Exception as e:
        draw_failed('lock_rect', e)
    try:
        img.draw_circle((int(cx), int(cy), int(max(2.0, radius))),
                        color=(0, 255, 0), thickness=2)
    except Exception as e:
        draw_failed('lock_circle', e)


def update_tracks(tracks, cands, frame_no):
    # Temporal filter, 2026-12-11 REWRITTEN around CONTINUITY (see the TRACK_*
    # block in the constants). Returns only the candidates whose track has been
    # seen for STABLE_HITS frames in a row -- but "seen" now means the track
    # could have MOVED there, not merely that something turned up nearby.
    # track = [cx, cy, vx, vy, streak, last_frame, misses_in_run]
    for t in tracks:
        if frame_no - t[5] > STABLE_GRACE + 1:
            t[4] = 0
            t[6] = 0
    stable = []
    for item in cands:
        b = item[1]
        cx = float(val(b, 'cx', 0)); cy = float(val(b, 'cy', 0))
        pick = None
        for t in tracks:
            if t[5] == frame_no:
                continue                      # already claimed by another blob
            # The residual is measured from where this track SAYS it will be,
            # not from where it was. That is the whole trick: a smoothly moving
            # ball is easy to associate, a teleporting patch is impossible to.
            px = t[0] + t[2]; py = t[1] + t[3]
            rx = cx - px; ry = cy - py
            miss = frame_no - t[5] - 1
            if miss > 4:
                miss = 4
            lim = TRACK_GATE_PX + TRACK_GATE_GROW_PX * float(miss)
            d = rx * rx + ry * ry
            if d > lim * lim:
                continue
            if pick is None or d < pick[0]:
                pick = (d, t, rx, ry)
        if pick is None:
            # Nothing this track could plausibly have become: start a new one.
            # A real ball only lands here on the frame it is born.
            t = [cx, cy, 0.0, 0.0, 1, frame_no, 0]
            tracks.append(t)
        else:
            t = pick[1]; rx = pick[2]; ry = pick[3]
            gap = frame_no - t[5]
            t[0] = t[0] + t[2] + TRACK_ALPHA * rx
            t[1] = t[1] + t[3] + TRACK_ALPHA * ry
            t[2] = clampf(t[2] + TRACK_BETA * rx, -TRACK_VMAX_PX, TRACK_VMAX_PX)
            t[3] = clampf(t[3] + TRACK_BETA * ry, -TRACK_VMAX_PX, TRACK_VMAX_PX)
            if gap <= STABLE_GRACE + 1:
                t[4] = t[4] + 1
                t[6] = t[6] + (gap - 1)
            else:
                t[4] = 1
                t[6] = 0
            t[5] = frame_no
        # A real ball is present in nearly EVERY frame. A track sighted only
        # every OTHER frame is not one object seen twice - it is two positions
        # of the SAME flickering blob alternating. Measured (verify_continuity
        # scenario 2): a 30 px zigzag built exactly two such tracks and the
        # plain STABLE_GRACE rule confirmed both, because each was greeted every
        # second frame. The residual gate cannot see that; this counter can. So
        # a run is discarded the moment it has accumulated > STABLE_GRACE misses.
        if t[6] > STABLE_GRACE:
            t[4] = 1
            t[6] = 0
        if t[4] >= STABLE_HITS:
            stable.append(item)
    # Keep enough tracks for the candidates actually present. The historical
    # fixed cap of 12 restarted every streak on a cluttered frame, so nothing
    # could ever confirm and the driver could not lock at all (measured: the
    # bench frame yields 43 candidates and no track passed streak 2 over 5
    # identical frames, while a 3-candidate frame locks normally). Cap is 4x
    # the candidate count with a floor of 12 so a normal frame is unchanged.
    keep = 12 if 4 * len(cands) < 12 else 4 * len(cands)
    del tracks[:-keep]
    return stable


def draw_candidate(img, blob, colour):
    # Thin box on a raw candidate, so the IDE shows what the detector sees.
    try:
        rect = val(blob, 'rect', None)
        if rect is not None:
            img.draw_rectangle(rect, color=colour, thickness=1)
    except Exception as e:
        draw_failed('candidate', e)


def draw_zone(img):
    # The middle ninth: the only region where a new target may be acquired.
    try:
        img.draw_rectangle((int(WEAK_X_MIN), int(WEAK_Y_MIN),
                            int(WEAK_X_MAX - WEAK_X_MIN),
                            int(WEAK_Y_MAX - WEAK_Y_MIN)),
                           color=(0, 160, 255), thickness=1)
    except Exception as e:
        draw_failed('zone', e)


def draw_gate(img, cx, cy, radius):
    # Retention search window, centred on the predicted position.
    try:
        img.draw_circle((int(cx), int(cy), int(max(2.0, radius))),
                        color=(255, 128, 0), thickness=1)
    except Exception as e:
        draw_failed('gate', e)


def draw_status(img, text, colour):
    try:
        img.draw_string((2, 2), text, color=colour, scale=2, mono_space=False)
    except Exception as e:
        draw_failed('status', e)


def set_leds(leds, found, blink_on):
    # LED1 red, LED2 green, LED3 off. Found is steady green; miss is red flash.
    try:
        leds[0].off(); leds[1].off(); leds[2].off()
        if found:
            leds[1].on()
        elif blink_on:
            leds[0].on()
    except Exception:
        pass


# 2026-12-16 SCHEME A: direct multi-servo bus frames for motion commands.
# Measured live with battery ON: the flashed STM32 image ignores $QJ!/$HT!/
# $ZZ!/$YZ!/$ZPY!/$YPY!/$TZ! (0 B, wheels stay still) on both COM9 and UART3,
# while direct {#007P...} frames (parse_action) and $WAKE! both mirror 62 B
# and drive/stop all four wheels.  Logical names ('$QJ!', '$ZZ!', '$YZ!',
# '$WAKE!') remain unchanged everywhere in logs/state/main.py write-gate;
# wire_cmd() translates only at this single UART write choke point.
# Wheel map & calibrated straight-line ratio (README 7.4, omv_direction_scan):
#   LF=007(+), RF=009(+), LR=006(+), RR=008(-)
#   $QJ! forward : LF=+99(1599) RF=+150(1650) LR=+100(1600) RR=+150(1350)
#   $HT! back    : LF=-150(1350) RF=-150(1350) LR=-150(1350) RR=-150(1650)
#   $ZZ! left    : LF=-150(1350) RF=+150(1650) LR=-150(1350) RR=+150(1350)
#   $YZ! right   : LF=+150(1650) RF=-150(1350) LR=+150(1650) RR=-150(1650)
# 2026-12-19 (5): equal 4-wheel straight speed v=900 (2400/2400/2400/0600)
# after two-segment floor diagnostic proved the legacy 99:150 left-right ratio
# pulled the car left while equal 4-wheel speed drove straight; turning speed
# ($ZZ!/$YZ!) kept unchanged at +/-300 (2x base):
#   LF=007(+), RF=009(+), LR=006(+), RR=008(-)
#   $QJ! forward : LF=+900(2400) RF=+900(2400) LR=+900(2400) RR=+900(0600)
#   $HT! back    : LF=-900(0600) RF=-900(0600) LR=-900(0600) RR=-900(2400)
#   $ZZ! left    : LF=-300(1200) RF=+300(1800) LR=-300(1200) RR=+300(1200)
#   $YZ! right   : LF=+300(1800) RF=-300(1200) LR=+300(1800) RR=-300(1800)
#   $WAKE! stop  : 62 B direct neutral frame (all P1500, works on old+new boards)
# 2026-12-21 (3): lowered turning speed +/-300 -> +/-150 (1350/1650, ~28 deg/s)
# for smooth continuous turning (TURN_SETTLE_MS=0) into the 16 px deadzone;
# straight speed stays equal 4-wheel v=900 (2400/2400/2400/0600):
DIRECT_SERVO_WIRE = True
WIRE_FRAMES = {
    '$QJ!': '{#007P2400T0000!#009P2400T0000!#006P2400T0000!#008P0600T0000!}',
    '$HT!': '{#007P0600T0000!#009P0600T0000!#006P0600T0000!#008P2400T0000!}',
    '$ZZ!': '{#007P1350T0000!#009P1650T0000!#006P1350T0000!#008P1350T0000!}',
    '$YZ!': '{#007P1650T0000!#009P1350T0000!#006P1650T0000!#008P1650T0000!}',
    '$WAKE!': '{#007P1500T0000!#009P1500T0000!#006P1500T0000!#008P1500T0000!}',
}


def wire_cmd(command):
    if DIRECT_SERVO_WIRE:
        return WIRE_FRAMES.get(command, command)
    return command


def send(uart, command):
    if uart is not None:
        try:
            uart.write(wire_cmd(command))
        except Exception:
            pass

# 2026-12-07: the mainboard LATCHES every motion command - the wheels keep doing
# whatever was last sent until something else arrives - so re-sending the same
# $QJ! every LOOP_MS (12.5 times a second) was pointless AND harmful: each repeat
# re-arms the servo ramp from wherever the wheels are, so the car never builds up
# speed and the stalled servos drag the shared 5 V rail down.  Measured on the
# real car: the camera's green LED visibly dimmed further on every blink during a
# LOCK run - the rail was sagging under the servos.
# Now a command is sent the moment it CHANGES - twice, 20 ms apart, because a
# burst test showed the mainboard echoing only about half of the frames it was
# sent - and otherwise only a slow keep-alive, which still covers a dropped one.
_sent = ['-', 0, 0]           # [cmd last sent, ticks_ms of that send, when its duplicate is due]
SEND_REPEAT_MS = 20           # gap before the duplicate that covers the mainboard's drop window


def send_flush(uart, now):
    # 2026-12-11 LATENCY: the duplicate send_cmd() owes is flushed HERE, at the
    # top of a frame, instead of inside a blocking sleep_ms(20).  That stall hit
    # on EVERY command change - exactly while the car is tracking and the bearing
    # crosses the deadzone - and cost 20 ms on top of a frame that is only about
    # 25-40 ms long.  Same two sends, same order, no stall.
    # A command superseded before its duplicate came due is deliberately NOT
    # re-sent: the newer command is already on the wire, and resending the older
    # one would re-apply a stale bearing.
    if _sent[0] != '-' and _sent[2] != 0 and time.ticks_diff(now, _sent[2]) >= 0:
        send(uart, _sent[0])
        _sent[2] = 0
    return _sent[0]


def send_cmd(uart, cmd, now):
    if cmd != _sent[0]:
        send(uart, cmd)
        # 2026-12-16 (2): schedule the duplicate from the ACTUAL post-scan TX
        # clock rather than stale loop-top `now`.  A 50..100 ms scan otherwise
        # made `now + 20` already expired, causing send_flush() to fire a
        # back-to-back colliding 62 B frame only 5 ms later.  Fall back to
        # `now` when synthetic clocks in offline unit tests do not mock ticks_ms.
        t_ref = now
        try:
            t_tx = time.ticks_ms()
            dt_tx = time.ticks_diff(t_tx, now)
            if 0 <= dt_tx <= 2000:
                t_ref = t_tx
        except Exception:
            pass
        _sent[0] = cmd; _sent[1] = now; _sent[2] = t_ref + SEND_REPEAT_MS
        # (b) 2026-12-07: exactly ONE line per CHANGE, stamped with `now` - the
        # same clock as the STATE and STOP lines.  A repeat and the KEEPALIVE
        # re-send below print nothing, so CMD == the transitions.
        # 2026-12-11: the duplicate this records is sent by send_flush() at the
        # top of the next frame, not by a blocking sleep here.
        print('CMD %s t=%d ms' % (cmd, int(now)))
    elif time.ticks_diff(now, _sent[1]) >= KEEPALIVE_MS:
        send(uart, cmd); _sent[1] = now
    return cmd


# 2026-12-07: plain-list state cells for the two default-OFF switches, kept in
# the same style as _sent just above and owned by the helper next to them.
_alive_t = [0]                # ticks_ms of the last $ALIVE!; 0 = not sent yet
_turn = ['-', 0, 0.0, 0.0, 0]  # [cmd, started, |dx| at start, best |dx|, forced until]


def log_stop(reason, now, lost_ms):
    # (a) 2026-12-07: THE stop timestamp.  WHY this exact format: the 2026-12-07
    # read_runlog.py companion parses
    #   STOP sent t=(\d+) ms reason=([a-zA-Z_]+) lost_ms=(\d+)
    # and reads the P7 latency off it; until now P7 had only a derived value.
    # Producers in this file: 'lost' (locked ball gone for STOP_AFTER_LOST_MS)
    # and 'crash' (the blob scan threw).  'exit'/'user' are launcher events.
    if lost_ms < 0:
        lost_ms = 0
    print('STOP sent t=%d ms reason=%s lost_ms=%d' % (int(now), reason, int(lost_ms)))


def maybe_alive(uart, now):
    # (d) 2026-12-07: serial heartbeat, called at the TOP of every weak_run()
    # iteration so it fires in EVERY state (hunt / confirm / lock / coast /
    # stopped) and before the slow frame snapshot.  Default OFF (ALIVE_MS = 0),
    # which is also the only value the 2026-12-06 firmware can honour: it has no
    # $ALIVE! branch.  When enabled this sends ONLY '$ALIVE!'; the motion
    # commands and their KEEPALIVE_MS re-send are not touched at all.
    if ALIVE_MS <= 0:
        return
    if _alive_t[0] != 0 and time.ticks_diff(now, _alive_t[0]) < ALIVE_MS:
        return
    send(uart, '$ALIVE!')
    _alive_t[0] = now


def steer_escape(now, cmd, dx):
    # (e) 2026-12-07: turn-stall escape, OFF by default.  dx is the signed
    # bearing error (cx - FRAME_W/2).  While the SAME turning command keeps
    # being asked for, |dx| is watched: if it never gets smaller for
    # TURN_ESCAPE_MS the turn is not working (roller skid stall), so a
    # TURN_ESCAPE_FWD_MS forward pulse goes out instead and normal steering
    # resumes afterwards.  With TURN_ESCAPE_MS = 0 this returns the command
    # unchanged and keeps no state, so behaviour is bit-for-bit the old one.
    if TURN_ESCAPE_MS <= 0:
        return cmd
    adx = dx if dx >= 0.0 else -dx
    if _turn[4] != 0:
        # Inside the forced forward pulse: hold $QJ! whatever the bearing says.
        if time.ticks_diff(now, _turn[4]) < TURN_ESCAPE_FWD_MS:
            return '$QJ!'
        _turn[4] = 0
        _turn[0] = '-'
    if cmd != _turn[0]:
        # A new steering command: (re)start the stall watch, remembering both
        # the |dx| it started from and the best (smallest) |dx| seen since.
        _turn[0] = cmd; _turn[1] = now; _turn[2] = adx; _turn[3] = adx
        return cmd
    if adx < _turn[3]:
        _turn[3] = adx                     # the error IS closing: remember it
    if (cmd != '$QJ!'
            and time.ticks_diff(now, _turn[1]) >= TURN_ESCAPE_MS
            and _turn[3] >= _turn[2]):
        # Held for TURN_ESCAPE_MS AND |dx| never got smaller than when the turn
        # started: the turn is not working, so escape with a forward pulse.
        _turn[4] = now
        print('TURN_ESCAPE %s held %d ms dx=%d best=%d'
              % (cmd, time.ticks_diff(now, _turn[1]), int(adx), int(_turn[3])))
        return '$QJ!'
    return cmd


def enc_target_mm(dist_mm):
    # Convert calibrated lens-to-ball ground distance into clamped STM32 $FWD mm.
    mm = int(round(float(dist_mm) - float(ENC_PICKUP_OFFSET_MM)))
    if mm < ENC_FWD_MIN_MM:
        mm = ENC_FWD_MIN_MM
    elif mm > ENC_FWD_MAX_MM:
        mm = ENC_FWD_MAX_MM
    return mm


def enc_parse_done(rx_text):
    # Scan rolling UART3 RX text for STM32 '$DONE:<REASON> ...!' completion frame,
    # ignoring interleaved 62 B {#007P...} servo frames and '$FWD:START ...!'.
    idx = rx_text.find('$DONE:')
    if idx < 0:
        return None, ''
    end = rx_text.find('!', idx)
    if end < 0:
        return None, ''
    body = rx_text[idx + 6:end]
    sp = body.find(' ')
    reason = body if sp < 0 else body[:sp]
    return reason, rx_text[idx:end + 1]


def enc_run_fwd(uart, dist_mm, leds, now):
    # Hand off final pickup distance to STM32 closed-loop wheel encoder controller:
    # send '$FWD:<mm>!' and wait for '$DONE:OK/TIMEOUT/NOENC ...!' with a single
    # start-ack retry and an outer OpenMV safety timeout.
    target_mm = enc_target_mm(dist_mm)
    fwd_str = '$FWD:%d!' % target_mm
    timeout_ms = ENC_WAIT_BASE_MS + target_mm * ENC_WAIT_MS_PER_MM
    # Clear stale UART3 RX bytes before issuing $FWD.
    if uart is not None:
        try:
            if hasattr(uart, 'any') and uart.any():
                uart.read()
            elif not hasattr(uart, 'any') and hasattr(uart, 'read'):
                uart.read()
        except Exception:
            pass
    _sent[0] = '$QJ!'
    _sent[1] = now
    _sent[2] = 0
    PULSE['dir'] = None
    print('ENC_FWD start target=%d mm raw_d=%d mm cmd=%s t=%d ms'
          % (target_mm, int(dist_mm), fwd_str, int(now)))
    send(uart, fwd_str)

    rx_buf = ''
    started = False
    retried = False
    t_log = now
    done_reason = None
    done_line = ''
    while True:
        t_cur = time.ticks_ms()
        elapsed = time.ticks_diff(t_cur, now)
        maybe_alive(uart, t_cur)
        if uart is not None:
            try:
                chunk = None
                if hasattr(uart, 'any'):
                    if uart.any():
                        chunk = uart.read()
                elif hasattr(uart, 'read'):
                    chunk = uart.read()
                if chunk:
                    if isinstance(chunk, (bytes, bytearray)):
                        s_chunk = chunk.decode('ascii', 'ignore')
                    else:
                        s_chunk = str(chunk)
                    rx_buf = (rx_buf + s_chunk)[-256:]
            except Exception:
                pass
        if not started and ('$FWD:START' in rx_buf or '$DONE:' in rx_buf):
            started = True
        done_reason, done_line = enc_parse_done(rx_buf)
        if done_reason is not None:
            break
        if (not started) and (not retried) and elapsed >= ENC_START_RETRY_MS:
            retried = True
            print('ENC_FWD retry cmd=%s t=%d ms' % (fwd_str, int(t_cur)))
            send(uart, fwd_str)
        if elapsed >= timeout_ms:
            done_reason = 'OPENMV_TIMEOUT'
            break
        set_leds(leds, True, False)
        if time.ticks_diff(t_cur, t_log) >= 500:
            t_log = t_cur
            # Keep main.py's USB_WATCH_LINES active while holding cmd=$QJ!
            # so /flash write-gate stays locked closed during motion.
            print('STATE ENC colour=None d=%dmm dx=0 cmd=$QJ! elapsed=%d started=%d'
                  % (target_mm, int(elapsed), 1 if started else 0))
        time.sleep_ms(20)

    end_t = time.ticks_ms()
    if done_reason == 'OPENMV_TIMEOUT':
        send(uart, '$STOP!')
        send(uart, STOP_CMD)
    else:
        send(uart, STOP_CMD)
    _sent[0] = STOP_CMD
    _sent[1] = end_t
    _sent[2] = 0
    PULSE['dir'] = None
    print('ENC_FWD done reason=%s elapsed=%d ms detail=%s'
          % (done_reason, int(time.ticks_diff(end_t, now)), done_line))
    log_stop('enc_' + done_reason.lower(), end_t, 0)
    return done_reason, end_t


def weak_run(cam, uart, leds):
    # Weak demo mode: nearest-first acquisition, bearing steering, and a lock
    # that survives short gaps:
    #   * acquire the NEAREST ball (smallest ground-plane range) that is not a
    #     background patch; the middle-ninth restriction is optional;
    #   * on acquisition LOCK that one ball: only its own colour is ever
    #     considered again, so a second ball cannot steal the lock;
    #   * while locked, STEER toward the ball by bearing: ball left -> $ZZ!,
    #     ball right -> $YZ!, inside TURN_DEADZONE_PX -> $QJ!;
    #   * a missing detection does NOT release the lock. For LOCK_COAST_MS the
    #     search follows a velocity prediction with a slowly widening gate, so
    #     a glare, a blink or something passing in front of the ball does not
    #     break the lock; after that the search widens but keeps the colour;
    #   * only STOP_AFTER_LOST_MS (1500 ms, 2026-12-14) without a detection stops
    #     the car - and that stop is not terminal any more: after PICKUP_PAUSE_MS
    #     the round restarts, so the car goes back to the search spin;
    #   * while the ball is missing the lock is held and NOTHING else can be
    #     acquired, and while there is no ball at all the car searches by
    #     duty-cycled turning (pulse-limited, see duty_command).
    locked = None
    lock_colour = None
    lock_cx = 0.0; lock_cy = 0.0; lock_r = 0.0; lock_d = -1.0
    lock_vx = 0.0; lock_vy = 0.0
    last_seen = 0
    terminated = False
    stop_since = time.ticks_ms()   # 2026-12-14: when the pickup stop began
    start_t = stop_since           # 2026-12-16 (2): startup hold window
    resume_n = 0
    cand_ok = False; cand_since = 0; cand_x = 0.0; cand_y = 0.0
    tracks = []
    blink_t = time.ticks_ms(); blink_on = False; last_send = 0
    status_t = 0
    last_cmd = '-'
    exposure_us = int(getattr(cfg, 'EXPOSURE_US', 20000))
    frame_no = 0
    print('VERSION 2026-12-06 13:20 zone_only=%s resume=%s confirm=%d ms'
          % (WEAK_ACQUIRE_ZONE_ONLY, WEAK_RESUME, WEAK_CONFIRM_MS))
    print('WEAK mode: acquire nearest -> steer by bearing, coast %d ms, stop at %d ms'
          % (LOCK_COAST_MS, STOP_AFTER_LOST_MS))
    # 2026-12-07: a run.log must say which switches were on, so the field run
    # can be read back without the source that was deployed.
    _fomo_ok = (_load_fomo()[0] is not None)
    print('SAFETY 2026-12-07 wake_on_start=%s alive_ms=%d turn_escape_ms=%d stop_after_lost_ms=%d fomo=%s white_ms=%s direct_wire=%s enc_fwd=%s'
          % (WAKE_ON_START, ALIVE_MS, TURN_ESCAPE_MS, STOP_AFTER_LOST_MS,
             _fomo_ok, WHITE_MULTISLICE, DIRECT_SERVO_WIRE, USE_ENCODER_FWD))
    print_range_check()
    while True:
        now = time.ticks_ms()
        # (d) 2026-12-07: first thing in the iteration, so the heartbeat is
        # refreshed in EVERY state and never skipped by a branch that holds or
        # continues.  No-op while ALIVE_MS = 0 (the shipped default).
        maybe_alive(uart, now)
        # Owe nothing to the previous frame: flush the duplicate of the last
        # command change before anything slow happens (see send_flush).
        send_flush(uart, now)
        if time.ticks_diff(now, blink_t) >= LED_BLINK_MS:
            blink_t = now; blink_on = not blink_on
        img = cam.snapshot()
        frame_no += 1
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
        # 2026-12-11 LATENCY: choose the SCAN WINDOW before scanning.  The scan is
        # the costliest step of the frame, and while a lock is held the ball can
        # only be inside the retention gate, so searching the rest of the frame
        # buys nothing and costs frame rate exactly when the car is steering.
        # The window IS the gate: same prediction, same radius, same growth rate,
        # so nothing the retention search could have found is lost.  When no lock
        # is held (acquisition, RESUME, terminated) this stays the full frame, so
        # the detection behaviour that finds a new ball is untouched.
        # Geometry: a 30 px gate scans 61x61 = 3721 px instead of 76800 px.
        scan_roi = (0, 0, FRAME_W, FRAME_H)
        if locked is not None:
            _lost0 = time.ticks_diff(now, last_seen)
            if _lost0 < LOCK_COAST_MS:
                _gr0 = min(LOCK_GATE_MAX_PX,
                           max(LOCK_GATE_BASE_PX, lock_r * LOCK_GATE_SCALE)
                           + LOCK_GATE_GROW_PX_S * (float(_lost0) / 1000.0))
                scan_roi = clip_scan_roi(lock_cx + lock_vx, lock_cy + lock_vy,
                                         _gr0 + SCAN_ROI_MARGIN_PX)
        # One scan per frame feeds both the logic and the overlay, so the IDE
        # always shows every candidate the detector accepted, in every state.
        try:
            cands = scan_candidates(img, adaptive, scan_roi)
        except Exception as e:
            # A scan that STILL throws must not kill the run (2026-12-06 field
            # crash: the app died on frame 3 and the car never got a command).
            # Hold with $TZ! and drop the lock for this frame: continuing to
            # drive on a failed scan would be steering blind.
            SCAN_ERR[0] += 1
            if SCAN_ERR[0] <= 6:
                print('SCAN_ERR %s: %s frame=%d' % (type(e).__name__, e, frame_no))
            # Measure before the lock is dropped, then hold with $TZ!.
            _crash_lost = time.ticks_diff(now, last_seen) if locked is not None else 0
            locked = None; lock_colour = None; lock_d = -1.0
            last_cmd = STOP_CMD
            send_cmd(uart, STOP_CMD, now)
            # (a) 2026-12-07: ONE crash-stop line per run.  A scan that keeps
            # failing would otherwise print one STOP line per loop iteration
            # and swamp the launcher's 150-line RAM ring.
            if SCAN_ERR[0] == 1:
                log_stop('crash', now, _crash_lost)
            time.sleep_ms(5)
            continue
        stable = update_tracks(tracks, cands, frame_no)
        if WEAK_ACQUIRE_ZONE_ONLY:
            draw_zone(img)
        # 2026-12-11: while a lock is held, draw ONLY the locked ball (it gets the
        # red/green overlay further down).  Every other accepted candidate is pure
        # noise for the operator - a second ball, a bright patch, a glare - and the
        # control law never looks at them anyway: retention restricts the candidate
        # list to lock_colour (gate_filter at 1388 and 1399), and the acquisition
        # branch below only runs while locked is None.  So this is an overlay-only
        # change; the driving behaviour is bit-for-bit the same.
        # Before a lock exists ALL stable candidates are still drawn, which is what
        # keeps HUNT / CONF debuggable.
        if locked is None:
            for _item in stable:
                draw_candidate(img, _item[1], (255, 255, 0))
        if time.ticks_diff(now, status_t) >= 1000:
            # One line per second in the IDE terminal, so the state is readable
            # even when the on-image text is too small in the preview.
            status_t = now
            if terminated:
                _st = 'STOP'
            elif locked is None:
                _st = 'CONF' if cand_ok else 'HUNT'
            else:
                _st = 'LOCK'
            # One line per second with everything a run.log needs: state, lock
            # colour, estimated range, bearing, the command actually sent and
            # the accepted-candidate count per colour, plus why candidates were
            # refused by the background rules (border/huge/band/fill).
            cnt = colour_counts(cands)
            _d = '-' if (locked is None or lock_d <= 0.0) else '%d' % int(lock_d)
            _dx = int(lock_cx - FRAME_W * 0.5) if locked is not None else 0
            print('STATE %s colour=%s d=%smm dx=%d cmd=%s white=%d yellow=%d orange=%d lost=%d med=%d bgr border=%d huge=%d band=%d fill=%d size=%d'
                  % (_st, str(lock_colour), _d, _dx, last_cmd, cnt[0], cnt[1], cnt[2],
                     time.ticks_diff(now, last_seen) if locked is not None else -1,
                     int(median_l), BG_REJECTS['border'], BG_REJECTS['huge'],
                     BG_REJECTS['band'], BG_REJECTS['fill'], BG_REJECTS['size']))
        if terminated:
            # Stopped after STOP_AFTER_LOST_MS without a detection. With WEAK_RESUME
            # any candidate seen for WEAK_RESUME_CONFIRM frames re-arms the run.
            # Re-arm only on a candidate that is BOTH temporally stable and
            # clean by the background rules, so a flickering wall patch cannot
            # restart the car after a legitimate stop.
            live = 0
            for _c in stable:
                if len(_c) > 3 and _c[3][1] and _c[3][0] > 0.0:
                    live += 1
            if WEAK_RESUME and live > 0:
                resume_n += 1
                if resume_n >= WEAK_RESUME_CONFIRM:
                    terminated = False; resume_n = 0
                    locked = None; lock_colour = None; lock_d = -1.0
                    print('STATE RESUME live=%d' % live)
                else:
                    draw_status(img, 'STOP+', (255, 0, 0))
                    set_leds(leds, False, blink_on)
                    last_cmd = STOP_CMD
                    send_cmd(uart, STOP_CMD, now)
                    time.sleep_ms(5)
                    continue
            else:
                resume_n = 0
                draw_status(img, 'STOP', (255, 0, 0))
                set_leds(leds, False, blink_on)
                last_cmd = STOP_CMD
                send_cmd(uart, STOP_CMD, now)
                # 2026-12-14 PICKUP -> NEXT ROUND.  The stop is not a terminal
                # state any more: hold still for PICKUP_PAUSE_MS (the resume path
                # above still gets its chance, so a ball that was merely hidden
                # re-arms the run instead of being abandoned), then drop the lock
                # and go back to hunting - which is where the search spin lives.
                if time.ticks_diff(now, stop_since) >= PICKUP_PAUSE_MS:
                    terminated = False; resume_n = 0
                    locked = None; lock_colour = None; lock_d = -1.0
                    cand_ok = False
                    PULSE['dir'] = None
                    print('PICKUP next round after %d ms stopped' % PICKUP_PAUSE_MS)
                time.sleep_ms(5)
                continue
        if locked is None:
            # Acquisition: the best temporally stable candidate anywhere in the
            # frame, unless the optional middle-ninth restriction is enabled.
            hit = pick_nearest(stable, True)
            bx = 0.0; by = 0.0
            if hit is not None:
                bx = float(val(hit[1], 'cx', 0)); by = float(val(hit[1], 'cy', 0))
                if WEAK_ACQUIRE_ZONE_ONLY and not (WEAK_X_MIN <= bx <= WEAK_X_MAX
                                                   and WEAK_Y_MIN <= by <= WEAK_Y_MAX):
                    hit = None
            if hit is None:
                # 2026-12-16 (2): hold STOP_CMD briefly at startup so a ball
                # already in view finishes STABLE_HITS=3 without a frame-1 blind
                # spin (which turned away from visible balls and spiked startup
                # servo current before locking).
                if time.ticks_diff(now, start_t) < STARTUP_HOLD_MS:
                    cand_ok = False
                    draw_status(img, 'WAIT', (255, 255, 0))
                    set_leds(leds, False, blink_on)
                    PULSE['dir'] = None
                    last_cmd = STOP_CMD
                    send_cmd(uart, STOP_CMD, now)
                    time.sleep_ms(5)
                    continue
                # 2026-12-19: instant brake-on-sight during continuous search.
                # At 2x spin speed (~56 deg/s, ~60 px/frame), waiting for
                # STABLE_HITS=3 while still spinning would sweep past the ball.
                # Braking the moment a valid bg_ok candidate appears holds the
                # ball steady so STABLE_HITS=3 + WEAK_CONFIRM_MS finish cleanly.
                if SEARCH_CONTINUOUS:
                    raw_hit = pick_nearest(cands, True)
                    if raw_hit is not None and WEAK_ACQUIRE_ZONE_ONLY:
                        _rx = float(val(raw_hit[1], 'cx', 0))
                        _ry = float(val(raw_hit[1], 'cy', 0))
                        if not (WEAK_X_MIN <= _rx <= WEAK_X_MAX
                                and WEAK_Y_MIN <= _ry <= WEAK_Y_MAX):
                            raw_hit = None
                    if raw_hit is not None:
                        draw_status(img, 'SPOT', (255, 255, 0))
                        set_leds(leds, False, blink_on)
                        PULSE['dir'] = None
                        last_cmd = STOP_CMD
                        send_cmd(uart, STOP_CMD, now)
                        time.sleep_ms(5)
                        continue
                # 2026-12-14/19 SEARCH: no lockable ball anywhere in the frame,
                # so rotate (continuously when SEARCH_SETTLE_MS=0) until one
                # appears.  Requirement: outermost loop after each pickup.
                cand_ok = False
                draw_status(img, 'HUNT+', (255, 255, 0))
                set_leds(leds, False, blink_on)
                cmd = duty_command(SEARCH_CMD, now, SEARCH_PULSE_MS, SEARCH_SETTLE_MS)
                last_cmd = cmd
                send_cmd(uart, cmd, now)
                time.sleep_ms(5)
                continue
            # Yellow first: one candidate must persist before it earns the lock.
            # While confirming we stay on that same candidate even if another
            # blob scores higher this frame; the streak only restarts when the
            # candidate we were confirming has really gone.
            if cand_ok:
                keep = None
                for _item in cands:
                    _x = float(val(_item[1], 'cx', 0))
                    _y = float(val(_item[1], 'cy', 0))
                    if (abs(_x - cand_x) <= WEAK_CONFIRM_TOL
                            and abs(_y - cand_y) <= WEAK_CONFIRM_TOL):
                        if keep is None or _item[0] > keep[0]:
                            keep = _item
                if keep is not None:
                    hit = keep
                    bx = float(val(keep[1], 'cx', 0))
                    by = float(val(keep[1], 'cy', 0))
                else:
                    cand_since = now
                    cand_x = bx; cand_y = by
            else:
                cand_ok = True
                cand_since = now
                cand_x = bx; cand_y = by
            held = time.ticks_diff(now, cand_since)
            if held < WEAK_CONFIRM_MS:
                draw_status(img, 'CONF %d' % held, (255, 255, 0))
                set_leds(leds, False, blink_on)
                last_cmd = STOP_CMD
                send_cmd(uart, STOP_CMD, now)
                time.sleep_ms(5)
                continue
            print('LOCKED %s after %d ms at %d,%d'
                  % (hit[2], held, int(bx), int(by)))
            locked = hit[1]; lock_colour = hit[2]
            lock_cx = bx; lock_cy = by
            lock_r = 0.5 * float(max(2, min(int(val(hit[1], 'w', 0)),
                                            int(val(hit[1], 'h', 0)))))
            lock_d = range_mm(lock_cy)
            lock_vx = 0.0; lock_vy = 0.0
            last_seen = now
        else:
            # Retention phase. The lock is kept across missing frames: the
            # search runs on a prediction, and the gate widens with the time
            # since the last real detection so a moving ball is still caught.
            lost_ms = time.ticks_diff(now, last_seen)
            pred_x = lock_cx + lock_vx; pred_y = lock_cy + lock_vy
            grow = LOCK_GATE_GROW_PX_S * (float(lost_ms) / 1000.0)
            gate_r = min(LOCK_GATE_MAX_PX,
                         max(LOCK_GATE_BASE_PX, lock_r * LOCK_GATE_SCALE) + grow)
            if lost_ms < LOCK_COAST_MS:
                hit = pick_best([_it for _it in gate_filter(
                    cands, pred_x, pred_y, lock_colour, gate_r)
                    if retention_ok(_it)])
                draw_gate(img, pred_x, pred_y, gate_r)
            else:
                # Coasted long enough: widen to the whole frame, but never change
                # colour, so the lock still cannot jump to another ball, and keep
                # the background rules STRICT. A ball that is merely hidden for a
                # few frames is caught by the gate search above; a ball that has
                # left the frame must let the lock die so the 1000 ms stop fires.
                # Measured: with the rules relaxed here the lock was held alive
                # for ever by border-touching white patches of an empty scene
                # (lost stuck at 165 ms, no $TZ! ever sent).
                hit = pick_best([_it for _it in gate_filter(cands, None, None,
                                                            lock_colour, None)
                                 if _it[3][1]])
            if hit is None:
                # Coast on the prediction so the gate follows the ball's path.
                # Clamp cy inside the usable ground band [WHITE_GROUND_Y_MIN..238]
                # so coasting can never drift above the 2500 mm horizon (d=5519 mm),
                # and damp velocity slightly each coast frame to prevent runaway
                # lateral drift into a spurious turn.
                lock_cx = clampf(pred_x, 2.0, float(FRAME_W) - 2.0)
                lock_cy = clampf(pred_y, float(WHITE_GROUND_Y_MIN), 238.0)
                lock_vx *= 0.8
                lock_vy *= 0.8
                # 2026-12-21: If a close, aligned ball exits the bottom edge
                # before hitting the in-frame ENC_HANDOFF_MM trigger, hand off
                # the remaining calibrated distance to STM32 wheel encoders
                # instead of blindly coasting STOP_AFTER_LOST_MS.
                _coast_dx = lock_cx - FRAME_W * 0.5
                if (USE_ENCODER_FWD and lock_d > 0.0
                        and lock_d <= ENC_COAST_HANDOFF_MM
                        and abs(_coast_dx) <= TURN_DEADZONE_PX * 1.5
                        and lost_ms >= ENC_COAST_TRIGGER_MS):
                    _rem_d = lock_d - float(lost_ms) * ENC_COAST_SPEED_MM_S
                    _, _end_t = enc_run_fwd(uart, _rem_d, leds, now)
                    locked = None; lock_colour = None; lock_d = -1.0
                    terminated = True
                    stop_since = _end_t
                    last_cmd = STOP_CMD
                    continue
                if lost_ms >= STOP_AFTER_LOST_MS:
                    # 2026-12-14: STOP_AFTER_LOST_MS (1500 ms) without the locked
                    # ball means the impeller has taken it, so the stop goes out
                    # and the NEXT ROUND starts after PICKUP_PAUSE_MS (see the
                    # terminated branch below).  The window itself is a HARD
                    # no-relock window: the coast search keeps lock_colour and the
                    # strict background rules, so nothing else can be acquired and
                    # the car is never stopped or turned away by other blobs.
                    # The send pattern is UNCHANGED: send_cmd() gives the
                    # immediate double send on the change, the line below is
                    # the extra third frame.
                    send_cmd(uart, STOP_CMD, now)
                    send(uart, STOP_CMD)              # belt and braces: this is THE required stop
                    # (a) 2026-12-07: unconditional - a P7 measurement must
                    # never be suppressed by state.  lost_ms is the measured
                    # time since the last real detection.
                    log_stop('lost', now, lost_ms)
                    locked = None; lock_colour = None; lock_d = -1.0
                    terminated = True
                    stop_since = now
                    continue
                # Still inside the coast window: keep the lock, keep steering on
                # the last bearing, and keep driving (with the same pulse-limited
                # turn gating as LOCK so a brief dropout cannot bypass duty_command).
                draw_lock_overlay(img, lock_cx, lock_cy, lock_r)
                draw_status(img, 'COAST %d' % lost_ms, (255, 160, 0))
                set_leds(leds, False, blink_on)
                _dx = lock_cx - FRAME_W * 0.5
                cmd = steer_escape(now, steer_command(_dx), _dx)
                cmd = duty_command(cmd, now)
                last_cmd = cmd
                send_cmd(uart, cmd, now)
                time.sleep_ms(5)
                continue
            blob = hit[1]
            nx = float(val(blob, 'cx', lock_cx)); ny = float(val(blob, 'cy', lock_cy))
            # 2026-12-11 CONTINUITY: alpha-beta update against the SAME prediction
            # the gate just searched, so the lock is a tracked trajectory rather
            # than a per-frame centroid readout. This used to hard-set
            # lock_cx = nx, which copied every centroid wobble straight into the
            # drawn box AND into steer_command() - the other half of the jumping.
            # Position and velocity now share the same residual, so they cannot
            # disagree with each other.
            rx = nx - pred_x; ry = ny - pred_y
            lock_cx = pred_x + LOCK_ALPHA * rx
            lock_cy = pred_y + LOCK_ALPHA * ry
            lock_vx = clampf(lock_vx + LOCK_BETA * rx, -LOCK_VEL_MAX_PX, LOCK_VEL_MAX_PX)
            lock_vy = clampf(lock_vy + LOCK_BETA * ry, -LOCK_VEL_MAX_PX, LOCK_VEL_MAX_PX)
            lock_r = 0.5 * float(max(2, min(int(val(blob, 'w', 0)),
                                            int(val(blob, 'h', 0)))))
            lock_d = range_mm(lock_cy)
            locked = blob; lock_colour = hit[2]
            last_seen = now
        draw_lock_overlay(img, lock_cx, lock_cy, lock_r)
        draw_status(img, 'LOCK', (0, 255, 0))
        set_leds(leds, True, False)
        # Bearing steering: the locked ball is the target, so turn toward it.
        _dx = lock_cx - FRAME_W * 0.5
        # 2026-12-21: When aligned inside deadzone and close enough to enter the
        # blind zone next frame, hand off exact lens-to-ball distance to STM32
        # wheel-encoder closed-loop drive ($FWD:<mm>! -> $DONE:...).
        if (USE_ENCODER_FWD and lock_d > 0.0 and lock_d <= ENC_HANDOFF_MM
                and abs(_dx) <= TURN_DEADZONE_PX):
            _, _end_t = enc_run_fwd(uart, lock_d, leds, now)
            locked = None; lock_colour = None; lock_d = -1.0
            terminated = True
            stop_since = _end_t
            last_cmd = STOP_CMD
            continue
        cmd = steer_escape(now, steer_command(_dx), _dx)
        # Pulse-limit the turn; a straight $QJ! passes straight through.
        cmd = duty_command(cmd, now)
        last_cmd = cmd
        send_cmd(uart, cmd, now)
        time.sleep_ms(5)

def main():
    cam = S.CSI()
    cam.reset(); cam.pixformat(S.RGB565); cam.framesize(S.QVGA)
    try:
        cam.auto_gain(False); cam.auto_whitebal(False)
        cam.auto_exposure(False, exposure_us=cfg.EXPOSURE_US)
    except Exception:
        pass
    uart = None
    try:
        from machine import UART
        uart = UART(3, 115200)
    except Exception:
        try:
            import pyb
            uart = pyb.UART(3, 115200)
        except Exception:
            pass
    send(uart, STOP_CMD)
    # (c) 2026-12-07: $WAKE! once at start-up.  z_main.c 499-502 ($WAKE!) and
    # 523-526 ($TZ!) have the same body - ai_mode = 0; car_run(0,0,0,0);
    # beep_on_times(1,100); - so it adds no side effect that the $TZ! above
    # does not already have; only a second 100 ms beep.  Single frame, like the
    # $TZ! above, so the start-up path stays symmetric.  WAKE_ON_START = False
    # removes it entirely.
    if WAKE_ON_START:
        send(uart, STOP_CMD)
    leds = []
    try:
        import pyb
        leds = [pyb.LED(1), pyb.LED(2), pyb.LED(3)]
    except Exception:
        pass
    if WEAK_MODE:
        weak_run(cam, uart, leds)
        return
    integral = 0.0; previous = 0.0; last_send = time.ticks_ms()
    blink_t = last_send; blink_on = False
    locked = None; lock_colour = None; lock_cx = 0.0; lock_cy = 0.0; lock_area = 0.0
    vel_x = 0.0; vel_y = 0.0
    miss_count = 0; pending = None; pending_count = 0
    weak_locked = None; weak_last_seen = 0; weak_done = False
    exposure_us = int(getattr(cfg, "EXPOSURE_US", 20000))
    frame_no = 0; adaptive = COLOURS
    print('PINGPONG PID ready UART3; white+orange adaptive LAB')
    while True:
        now = time.ticks_ms()
        if time.ticks_diff(now, blink_t) >= LED_BLINK_MS:
            blink_t = now; blink_on = not blink_on
        img = cam.snapshot()
        frame_no += 1
        median_l = frame_median(img)
        adaptive = adapted_colours(median_l)
        # Exposure feedback is deliberately slow, bounded, and hysteretic.
        if frame_no % EXPOSURE_UPDATE_FRAMES == 0:
            delta = median_l - EXPOSURE_TARGET_MEDIAN
            if abs(delta) > EXPOSURE_HYSTERESIS:
                step = -EXPOSURE_STEP_US if delta > 0 else EXPOSURE_STEP_US
                exposure_us = max(EXPOSURE_MIN_US, min(EXPOSURE_MAX_US, exposure_us + step))
                try:
                    cam.auto_exposure(False, exposure_us=exposure_us)
                except Exception:
                    pass
        # Predict from previous accepted measurements; gate all locked tracks.
        pred_x = lock_cx + vel_x; pred_y = lock_cy + vel_y
        if WEAK_MODE and weak_locked is not None:
            hit = best_ball(img, lock_cx, lock_cy, True, adaptive)
        else:
            hit = best_ball(img, pred_x, pred_y, locked is not None, adaptive)
        if hit is not None and WEAK_MODE and weak_locked is None:
            bx = float(val(hit[1], 'cx', 0)); by = float(val(hit[1], 'cy', 0))
            if not (WEAK_X_MIN <= bx <= WEAK_X_MAX and WEAK_Y_MIN <= by <= WEAK_Y_MAX):
                hit = None
            else:
                weak_locked = True
                weak_last_seen = now
        if hit is None:
            if WEAK_MODE and weak_locked and time.ticks_diff(now, weak_last_seen) >= STOP_AFTER_LOST_MS:
                send(uart, STOP_CMD)
                set_leds(leds, False, blink_on)
                weak_done = True
                time.sleep_ms(20)
                continue
            miss_count += 1
            if locked is not None and miss_count <= COAST_FRAMES:
                # Short coast: use predicted position and retain the last blob shape.
                lock_cx = pred_x; lock_cy = pred_y
                hit = (0.0, locked, lock_colour)
            else:
                # Keep the old lock memory while reacquisition is blocked.  This
                # prevents the next unrestricted frame from jumping to another
                # ball immediately after a short glare/occlusion.
                if miss_count > RELOCK_MISSES:
                    locked = None; lock_colour = None
                    pending = None; pending_count = 0
                integral = 0.0; previous = 0.0
                set_leds(leds, False, blink_on)
                if time.ticks_diff(now, last_send) >= KEEPALIVE_MS:
                    # Field test: one known white ball is in view; keep the car
                    # moving/searching instead of stopping on a transient miss.
                    send(uart, '$QJ!'); last_send = now
                time.sleep_ms(5)
                continue
        else:
            prior_misses = miss_count
            miss_count = 0
            if WEAK_MODE and weak_locked:
                weak_last_seen = now
            candidate = hit[1]
            # A distant jump may replace the lock only after a long loss;
            # otherwise it must pass the normal prediction gate.
            if locked is None or same_target(candidate, pred_x, pred_y, lock_area) or prior_misses > RELOCK_MISSES:
                locked = candidate; lock_colour = hit[2]; pending = None; pending_count = 0
            else:
                # A replacement must itself remain stable for several frames.
                # Reset confirmation if the proposed ball jumps to a different
                # candidate; this prevents specular flicker from accumulating
                # confirmations for unrelated balls.
                if pending is None:
                    pending = candidate
                    pending_count = 1
                elif same_target(candidate,
                                 float(val(pending, 'cx', 0)),
                                 float(val(pending, 'cy', 0)),
                                 float(val(pending, 'pixels', 0))):
                    pending_count += 1
                else:
                    pending = candidate
                    pending_count = 1
                if pending_count >= CONFIRM_FRAMES:
                    locked = candidate; lock_colour = hit[2]; pending = None; pending_count = 0
                else:
                    hit = (0.0, locked, lock_colour)
        _, blob, colour = hit
        old_x = lock_cx; old_y = lock_cy
        new_x = float(val(blob, 'cx', lock_cx)); new_y = float(val(blob, 'cy', lock_cy))
        # Update velocity only on real detections; coast keeps prediction stable.
        if miss_count == 0 and locked is not None:
            vel_x = max(-35.0, min(35.0, new_x - old_x)); vel_y = max(-35.0, min(35.0, new_y - old_y))
        lock_cx = new_x; lock_cy = new_y; lock_area = float(val(blob, 'pixels', lock_area))
        draw_ball_overlay(img, blob)
        cx = float(val(blob, 'cx', FRAME_W / 2)); err = cx - FRAME_W / 2
        integral = max(-500.0, min(500.0, integral + err))
        derivative = err - previous; previous = err
        output = KP * err + KI * integral + KD * derivative
        set_leds(leds, True, False)
        if abs(err) <= ERR_DEADZONE:
            command = '$QJ!'
        elif output < 0:
            command = '$ZZ!'
        else:
            command = '$YZ!'
        if time.ticks_diff(now, last_send) >= KEEPALIVE_MS:
            send(uart, command)
            last_send = now
        # Avoid a busy loop: this also leaves USB/IDE and the sensor scheduler time.
        time.sleep_ms(5)


main()