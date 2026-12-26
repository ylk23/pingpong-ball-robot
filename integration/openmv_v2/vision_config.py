# ===========================================================================
# vision_config.py  -  CENTRAL PARAMETER HEADER  (single source of truth)
# ===========================================================================
#
# WHY THIS FILE EXISTS
# --------------------
# This robot has many numbers that can only be settled on site: lighting,
# floor colour, camera mounting height and angle, how large a ball appears
# at a given distance. If those numbers are scattered across several scripts,
# every tuning session becomes a hunt, and two scripts can silently disagree.
#
# RULE
# ----
#   Every tunable number lives HERE and nowhere else.
#   Scripts do:   import vision_config as cfg
#   then use cfg.NAME.  No magic numbers inside algorithm code.
#
# HOW TO READ A PARAMETER LINE
# ----------------------------
#   NAME = value      # <unit> | <range> step <step> | <what it does>
#     unit  : px / mm / ms / none
#     range : the span worth trying during field tuning
#     step  : the increment to move by, so tuning is systematic
#
# THREE SUPPORTING RULES
# ----------------------
#   R1  Unit goes in the name or the comment. Length is always _PX or _MM,
#       time is always _MS. Never mix mm and px silently.
#   R2  Derived values are NOT parameters. u_c = FRAME_WIDTH // 2 is computed
#       by a helper below, so it can never disagree with FRAME_WIDTH.
#   R3  Any value not yet measured must be marked UNCALIBRATED, so it cannot
#       be mistaken for a real measurement.
#
# HARD CONSTRAINT (board deployment)
# ----------------------------------
#   On-board OpenMV scripts must be PURE ASCII. Do not add Chinese characters
#   to this file or to any script that imports it, or MicroPython will fail to
#   compile. Write to the board with WriteAllBytes, because Copy-Item may add
#   a BOM header which also breaks compilation:
#     [System.IO.File]::WriteAllBytes("F:\vision_config.py",
#         [System.IO.File]::ReadAllBytes("...\vision\vision_config.py"))
#
#   DEPLOYMENT: this file and the script using it must both sit in F:\ root,
#   otherwise "import vision_config" will not resolve.
# ===========================================================================


# ---------------------------------------------------------------------------
# 1. IMAGE / CAMERA
# ---------------------------------------------------------------------------

FRAME_SIZE_NAME = "QVGA"      # none | QVGA / VGA | resolution preset
FRAME_WIDTH = 320             # px   | fixed | must match FRAME_SIZE_NAME
FRAME_HEIGHT = 240            # px   | fixed | must match FRAME_SIZE_NAME

PIXFORMAT_GRAYSCALE = True    # none | True / False | False = RGB565 (needed only
                              #        if colour thresholds come back later)

AUTO_GAIN = False             # none | True / False | keep False so brightness is
                              #        repeatable between frames and sessions
AUTO_WHITE_BALANCE = False    # none | True / False | harmless in grayscale, kept
                              #        for when colour is re-enabled
AUTO_EXPOSURE = False         # none | True / False | measured 2026-11-08: with
                              #        auto exposure the frame sat at L mean 23
                              #        with 57% near-black pixels - unusable. It is
                              #        now pinned manually, same reasoning as gain:
                              #        repeatable brightness between frames.
EXPOSURE_US = 20000           # us   | 1000..40000 step 1000 | only used when
                              #        AUTO_EXPOSURE is False. Bench sweep:
                              #        8000 = too dark, 20000-24000 = good balance,
                              #        64000 = floor highlights start to blow out.
                              #        RE-CHECK AT THE VENUE - this value depends on
                              #        the lighting, and the venue is much brighter
                              #        than the bench it was measured on.

INVERT_IMAGE = False          # none | True / False | inverts the grayscale image
                              #        before detection.
                              #        WARNING: this does NOT help find_circles.
                              #        Sobel magnitude is sqrt(gx^2+gy^2), which is
                              #        independent of edge polarity, so a light ball
                              #        on a dark floor and a dark ball on a light
                              #        floor produce the SAME gradient strength.
                              #        Inverting is only useful for binary
                              #        thresholding / find_blobs (colour work).


# ---------------------------------------------------------------------------
# 2. MIDLINE BAND  (the only region this probe looks at)
# ---------------------------------------------------------------------------
# The camera points sideways into the field, so image column = azimuth and
# image row = distance. Restricting to the middle columns is therefore a
# geometric slice, not a crude crop: it means "balls roughly straight ahead
# of the camera". See the design document, section 2.6.

MIDLINE_U_PX = FRAME_WIDTH // 2   # px | derived from FRAME_WIDTH | do NOT hand
                                  #      edit; change FRAME_WIDTH instead

MIDLINE_HALF_WIDTH_PX = 40    # px   | 10..160 step 5 | half width of the accepted
                              #        band around the midline. NOTE: this can be
                              #        derived from the ball radius rather than
                              #        fixed, see the design document section 2.6

BAND_TOP_PX = 0               # px   | 0..FRAME_HEIGHT step 10 | top of the searched
                              #        rows. Raise it to ignore the far field when
                              #        the detection range is not good enough yet
BAND_BOTTOM_PX = FRAME_HEIGHT # px   | 0..FRAME_HEIGHT step 10 | bottom of the
                              #        searched rows. Lower it to ignore the floor
                              #        right under the car


# ---------------------------------------------------------------------------
# 3. CIRCLE DETECTION  (Hough) - the ONLY detector used in this probe
# ---------------------------------------------------------------------------
# No colour threshold is used on purpose. This probe answers one question:
# does a circular edge show up on the midline at all?

CIRCLE_THRESHOLD = 2000       # none | 500..5000 step 100 | Hough accumulator
                              #        cut-off. Lower it if real balls are missed;
                              #        raise it if the floor produces phantom circles
                              #        IMPORTANT: a circle's magnitude is the SUM of
                              #        the Sobel magnitudes of all its edge pixels,
                              #        so it scales with radius (2*pi*r). A small
                              #        or soft-edged ball accumulates much less than
                              #        a large crisp one. When you get ZERO hits,
                              #        drop to 500 first to prove anything at all is
                              #        detectable, then raise back until false
                              #        positives disappear.

# Hough search steps. Bigger = faster but coarser. The defaults (x_stride=2,
# y_stride=1) are already tuned for small features, so leave them alone unless
# you are fighting the frame rate.
CIRCLE_X_STRIDE = 2           # px   | 1..8 step 1 | x pixels skipped in the Hough
                              #        vote. 2 is the OpenMV default
CIRCLE_Y_STRIDE = 1           # px   | 1..8 step 1 | y pixels skipped in the Hough
                              #        vote. 1 is the OpenMV default

CIRCLE_R_MIN_PX = 2           # px   | 1..10 step 1 | smallest radius searched.
                              #        Below about 3 px detection is unreliable
CIRCLE_R_MAX_PX = 40          # px   | 10..120 step 5 | largest radius searched.
                              #        Must be >= the biggest ball you expect when
                              #        it is close to the camera. NOTE: it must also
                              #        stay <= min(ROI_w, ROI_h)/2, otherwise the
                              #        search may return nothing at all. With the
                              #        default band (80 px wide) the usable ceiling
                              #        is 40, which is exactly what is set here.
CIRCLE_R_STEP = 2             # px   | 1..4 step 1 | radius resolution. Smaller is
                              #        finer but slower

# Margins are "minimum separation between two accepted circles".
# The OpenMV defaults (10) are far too large for a ball only a few px across,
# which is the usual cause of "find_circles returns nothing".
CIRCLE_X_MARGIN_PX = 4        # px   | 2..20 step 1 | min x separation of centres
CIRCLE_Y_MARGIN_PX = 4        # px   | 2..20 step 1 | min y separation of centres
CIRCLE_R_MARGIN_PX = 3        # px   | 1..20 step 1 | min separation of radii

CIRCLE_MAGNITUDE_MIN = 0      # none | 0..5000 step 250 | drop weak circles.
                              #        0 keeps everything, which is what you want
                              #        while you are still mapping the problem


# ---------------------------------------------------------------------------
# 4. BALL PHYSICAL SIZE  and  DISTANCE ESTIMATE
# ---------------------------------------------------------------------------

BALL_DIAMETER_MM = 40.0       # mm   | fixed | official size of a ping-pong ball.
                              #        Measure your own balls before trusting this
BALL_RADIUS_MM = BALL_DIAMETER_MM * 0.5   # mm | derived | do not hand edit

F_X_PX = 295.0                # px   | RE-MEASURED 2026-11-09. Was 280.
                              #        This is the single constant that converts
                              #        pixels to distance:
                              #          d_mm = BALL_RADIUS_MM * F_X_PX / r_px
                              #
                              # WHY IT MOVED FROM 280 TO 295, and why the reason is
                              # not a better tape measure. A controlled experiment on
                              # 2026-11-09 held the ball FIXED at 400 mm and toggled
                              # only the extra lamp:
                              #   light ON   ball core L=57 B=40   F = 294.2 / 293.6 (QVGA)
                              #                                        295.0 / 295.8 (VGA)
                              #   light OFF  ball core L=17 B=19   F = 269.2 / 266.5 (QVGA)
                              #                                        266.9 / 269.0 (VGA)
                              # Same distance, same lens, same exposure: F moved 10.0
                              # percent. So the old spread was never really optical.
                              #
                              # The mechanism is in the blob SHAPE, not the geometry.
                              # The dim blob is SMALLER but ROUNDER (roundness 0.99 vs
                              # 0.87): a complete, clean disc that is uniformly shrunk.
                              # That is the signature of a threshold cutting inside the
                              # limb, not of a blurred or distorted ball. The ball's A
                              # barely moves with illumination (14 -> 15) but its B
                              # collapses (40 -> 19), and the old floor was the fixed
                              # B >= 6: on a bright ball B decays 40 -> 6 over a long
                              # way out, on a dim one 19 -> 6 over a short one.
                              #
                              # 295 is the value when the mask reaches the true
                              # silhouette. CONFIRMED BLIND on 2026-11-09, ball at a
                              # taped 350 mm, extra lamp ON, operator withholding the
                              # distance: four estimators agreed to 0.5 percent and
                              # gave 336 mm with F=280 (-4.0 percent) and 354 mm with
                              # F=295 (+1.1 percent). Two independent runs, two
                              # distances, same conclusion.
                              #
                              # 295 is only right while the mask is complete. That is
                              # what the ADAPT_B_* block below exists to guarantee;
                              # read it before touching either number.
                              #
                              # MEASUREMENT (onboard/_cal2.py, _cal3.py, _cal4.py;
                              # 3 frames each): ball on a table, D = lens plane to
                              # the ball's CENTRE (as stated by the operator), lens
                              # centre 7 mm above the table plane. Silhouette WIDTH,
                              # which is immune to any vertical crop offset:
                              #   D = 150 mm ->  76 ..  78 px -> r = 38.0 .. 39.0
                              #   D = 100 mm -> 112 .. 113 px -> r = 56.0 .. 56.5
                              #   D =  80 mm -> 136 .. 140 px -> r = 68.0 .. 70.0
                              # The pair on each line is a strict yellowness mask
                              # (B >= 25) and a looser one (B >= 20).
                              #
                              # SPREAD, and why 280 rather than any single reading:
                              #   F = D * r / 20 gives 285/280/272 for the strict mask
                              #   and 292/282/278 for the loose one, so it DRIFTS DOWN
                              #   as the ball comes closer, about 5 percent end to end.
                              #   Least squares over all six readings: 279.4. The drift
                              #   is not explained yet - the strict mask loses the
                              #   ball's limb up close (roundness 0.97 -> 0.80) and the
                              #   row profile puts the lower half consistently inside a
                              #   circle; barrel distortion pulling the outermost ~85 px
                              #   of the frame inwards would look exactly like this.
                              #   Do not expect better than a few percent.
                              #
                              # RECALIBRATE AT RANGE IF YOU CAN: these points are
                              # 80..150 mm but the car runs at 800..2000 mm, a 10x
                              # extrapolation. The 1/d law is pure geometry so it
                              # should hold, but one ball at a taped 1 m would settle
                              # it properly
                              #
                              # Every time, the configured orange range over-read badly
                              # (112 px at 150 mm, 138 at 100, 154 at 80) because it
                              # also catches the ball's glow on the table: the widest
                              # row of the orange blob sits far ABOVE the ball. A pure
                              # yellowness mask (ball near B=40, white table near B=5)
                              # isolated the ball cleanly. Reading the orange bbox
                              # instead would have given 420, 345, 308 - wrong three
                              # times over, in both directions.
                              #
                              # CROSS-CHECK that condemns the old 714: the earlier
                              # bench test (ball roughly 1 m away, by eye) measured
                              # r_eq 4.6..4.9. 714 would put that ball at 3.0 m; 280
                              # puts it at 1.2 m, which matches what was seen. So 714
                              # was ~2.5x too large in the unsafe direction - it would
                              # have over-reported every distance.
                              #
                              # WHAT THIS COSTS: at 2 m the ball is only
                              # r = 280 * 20 / 2000 = 2.8 px, i.e. 25 px of area,
                              # which sits right at R_PX_RELIABLE_MIN. There is no
                              # margin left at the long end of the claimed 2 m range.
                              #
                              # VERTICAL GEOMETRY, still unexplained: the fitted
                              # silhouette centre sits 21.0 px below the image centre
                              # at 150 mm and 30.0 px at 100 mm, where a lens 7 mm
                              # above the table predicts 24.4 and 36.7. Solving both
                              # distances together gives 20-h = 9.6 mm, i.e. the lens
                              # behaves as if ~10.4 mm above the table (or ~9 mm if the
                              # QVGA crop is assumed perfectly centred). So the stated
                              # 7 mm, the ball's true radius, or the principal plane's
                              # position is off by 2-3 mm somewhere. It does NOT touch
                              # F_X_PX, which comes from the WIDTH of the silhouette
                              # and is therefore immune to any vertical crop offset -
                              # but until this is explained, do not use the ball's
                              # image y as a range cue; use r_px.
                              #
                              # The camera on this rig is mounted INVERTED: the table
                              # images at the TOP of the frame, so image y grows as
                              # world height DECREASES. Any code that maps image y to
                              # a world direction must account for it
                              #
                              # AT 1 m (onboard/_m1.py, 2026-11-09): the operator
                              # placed the orange ball with its EDGE 1000 mm from the
                              # lens, so its CENTRE was at 1020 mm, where
                              #   r_px = 280 * 20 / 1020 = 5.49 px   (11 px across)
                              # Measured, and the two resolutions agree independently:
                              #   QVGA r_eq 5.11/4.89/5.01 -> F = 261/249/256, mean 255
                              #   VGA  r_eq 10.26/10.03 -> F = 523/512, /2 = 262/256
                              # (QVGA is a 2x downscale of VGA here, confirmed by the
                              #  blob centre mapping (170,115) -> (341,231), so
                              #  F_VGA = 2 * F_QVGA and the two ARE comparable.)
                              # So the 10x extrapolation from 80..150 mm to 1 m holds
                              # to about 8 percent, and it errs LOW: the operating
                              # range reads ~257 where the bench says 280.
                              #
                              # That is a SEGMENTATION effect, not optics, and it grows
                              # with range: with this fixed exposure the ball's core
                              # falls from L=73 (B=40) at 150 mm to L=22 (B=21) at 1 m,
                              # so its dim limb drops under the colour threshold and the
                              # blob shrinks before the ball does. Defocus looks
                              # identical - CHECK WHAT DISTANCE THE LENS IS ACTUALLY
                              # FOCUSED AT, because every calibration here was done at
                              # 80..150 mm and a lens focused there is NOT focused at
                              # 1 m.
                              #
                              # THE REAL CEILING IS QUANTISATION, not thresholding:
                              #   d = 1000 mm -> r = 5.6 px -> +-1 px is +-18 percent
                              #   d = 1500 mm -> r = 3.7 px -> +-1 px is +-27 percent
                              #   d = 2000 mm -> r = 2.8 px -> +-1 px is +-36 percent
                              # A blob's edges land on whole pixels, so at 2 m one pixel
                              # of boundary error is a third of the range. THAT, not the
                              # threshold, is what makes the far end of the claimed 2 m
                              # range marginal. At 1 m the QVGA blob is already little
                              # more than a 10x10 square, while the same ball at VGA is
                              # a clean disc - which is why VGA is worth its frame cost
                              # if range accuracy ever has to improve

ENABLE_DISTANCE_ESTIMATE = True  # none | True / False | print a rough distance.
                                 #        It is only as good as F_X_PX, and it is
                                 #        NOT a world coordinate

R_PX_RELIABLE_MIN = 3.0       # px   | 2..8 step 0.5 | below this the radius is too
                              #        coarse to trust, so the distance is flagged


# ---------------------------------------------------------------------------
# 4B. GROUND-PLANE RANGE  (2026-11-23, replaces the pixel-radius estimate)
# ---------------------------------------------------------------------------
# WHY THE RADIUS ESTIMATE WAS RETIRED
# -----------------------------------
#   d = BALL_RADIUS_MM * F_X_PX / r_px is pure pixel quantisation: one pixel of
#   silhouette edge is +-18 percent at 1 m and +-36 percent at 2 m (see the
#   table at R_PX_RELIABLE_MIN). It also reads a white ball ~21 percent SHORT,
#   because the area cue under-reads a white silhouette, and it needs the ball
#   FULLY visible - an occluded ball has no honest r_px at all.
#
# WHY THE FLOOR IS BETTER
# -----------------------
#   The floor is a plane and the camera stands on it, so the depression angle
#   of a point on that plane IS its distance: tan(theta) = h / d. In the image
#   the same angle is read from the horizon of that plane, which is a fixed
#   row, so
#
#       d_mm = h_mm * F_Y_PX / (v_px - V_HORIZON_PX)      <- PARAXIAL, 2026-11-23
#
#   UPDATED 2026-12-06 (user-confirmed mount 500 mm / 12 deg): the form above is
#   the paraxial approximation - it drops the (1 + tan(tilt) * h/d) factor of the
#   projection. On the old 346 mm mount that factor was ~1.02, i.e. a 2% error
#   nobody would notice; on this mount it reaches 1.13, so the paraxial form
#   reads 5.7% high at 1.0 m and 8.6% high at the bottom row (712 mm real vs
#   779 mm paraxial). The model used from here on is the EXACT tilted-plane
#   projection, with the same expression the demo driver uses:
#
#       d_mm = h (F cos t - u sin t) / (u cos t + F sin t),   u = v - v_centre
#
#   which, divided through by cos t, is  d_mm = h (F - u tan t) / (u + F tan t).
#   It equals the paraxial form at the horizon and at the image centre. Every
#   module that reads a range must go through row_to_range_mm()/
#   range_mm_to_row() below so the two models cannot drift apart again.
#
#   with h_mm = CAM_HEIGHT_MM - BALL_CENTRE_MM when v_px is the ball's CENTRE
#   row (the centre sits one ball radius above the floor). One pixel of row is
#   about 10 mm at 1 m and 40 mm at 2 m, i.e. 1-2 percent: an order of
#   magnitude better than the radius method, blind to colour, and it survives
#   partial occlusion because a fitted centre is still a centre.
#
# WHY THE CENTRE ROW AND NOT THE BOTTOM EDGE
# ------------------------------------------
#   The bottom edge lies on the floor, which is exactly where the contact
#   shadow and (on a glossy floor) the specular twin live; both are documented
#   at F_X_PX and in section 10 as the reason a bounding-box height cannot be
#   trusted. The centre of the fitted circle is unbiased by either.
#
# WHAT IT COSTS: TWO NUMBERS, AND THE TILT DOMINATES
# --------------------------------------------------
#   F_Y_PX        focal length in VGA pixels. Pixels are square, so it is the
#                 horizontal F_X_PX scaled QVGA -> VGA, i.e. 2 * 295 = 590.
#                 (docs/DEPLOY-CHECKLIST.md records the same: VGA uses 590.)
#   V_HORIZON_PX  image row of the ground horizon at VGA. It depends only on
#                 the mounting TILT, so it must be MEASURED ON THIS CAR. A 5 px
#                 error is 5 percent at 2 m, but a wrong tilt is not a small
#                 error - it is a wrong answer, hence RANGE_CALIBRATED below.
#   Calibrate with:  python pc/calib_ground_range.py 500:cy1 1000:cy2 1500:cy3
#   (park the ball at tape-measured distances, read cy from the TBALL log
#   line). Until that has been run on this car, every printed range carries a
#   '*' so an uncalibrated number cannot be mistaken for a measured one.

CAM_HEIGHT_MM = 500.0         # mm   | UPDATED 2026-11-30 from the new mount:
                              #        lens centre -> floor, car on its wheels.
                              #        The whole model scales linearly with it.

BALL_CENTRE_MM = BALL_RADIUS_MM   # mm | derived | the centre is one radius
                              #        above the floor, so it sits 20 mm closer
                              #        to the lens than the floor point below it

CAL_FRAME_HEIGHT = 480        # px   | fixed | the two constants below are
                              #        quoted at VGA, which is what the live
                              #        demo runs; do not hand edit

F_Y_PX = 2.0 * F_X_PX         # px   | derived | 590 at VGA. Do not hand edit;
                              #        change F_X_PX instead, and re-check that
                              #        the working frame is still VGA

TILT_TAN = 0.3612055          # -    | tan(19.86 deg). 2026-12-06 FINAL, three
                              #        tape points (the same day replaced 12 deg,
                              #        then a one-point 19.7 deg, then a two-point
                              #        19.89 deg). Mount: lens centre 500 mm above
                              #        the floor, camera tilted DOWN 19.86 deg.
                              #        (120-13.44)/295 differs from this by 4e-5,
                              #        i.e. 0.004 px, so horizon and tilt agree.
V_HORIZON_PX = 26.89          # px   | DERIVED 2026-12-06 from the 19.86 deg tilt:
                              #          v_horizon = row_centre - F_Y * tan(tilt)
                              #                    = 240 - 590 * tan(19.86 deg)
                              #                    = 240 - 213.11 = 26.89 px at VGA
                              #        (QVGA: 120 - 295 * tan(19.86 deg) = 13.44 px.)
                              #        Grounded in TWO tape measurements: the ball
                              #        centre reads QVGA row 129.8 at 1.20 m and row
                              #        87.0 at 2.00 m (lit cap + dark band midpoint).
                              #        The single-parameter fit gives 19.89 deg and
                              #        predicts 129.84 (+0.04 px) and 86.94 (-0.06 px)
                              #        - rms <= 0.1 px, about 2 mm on the ground. A
                              #        third tape point is promised; if it moves
                              #        anything it only moves V_HORIZON_PX/TILT_TAN,
                              #        because h = 500 mm and F_Y = 590/295 px are
                              #        pinned.
                              #        Row 240 is the VGA image centre. This assumes
                              #        the lens has no vertical offset and the tilt is
                              #        exactly 12 deg, both from the 2026-12-06
                              #        bracket the user confirmed on site.
                              #        SUPERSEDED and must NOT be mixed in:
                              #          - 2026-11-30 guess: 500 mm / 15 deg -> 81.9
                              #          - 2026-12-06 am: 500 mm / 12 deg -> 114.59
                              #          - 2026-12-06 pm: 500 mm / 19.7 deg -> 28.4
                              #            (one tape point only)
                              #          - 2026-12-06 pm: 500 mm / 19.89 deg -> 26.5
                              #            (two tape points)
                              #          - 2026-11-23 sweep: 346 mm / 4.88 deg
                              #            -> 189.6 (that bracket is off the car)
                              #        h = 500 mm and F = 590 px are PINNED; the
                              #        field fit therefore touches V_HORIZON_PX only:
                              #          python pc/calib_ground_range.py --f 590 \
                              #              1000:cy1 1500:cy2 2000:cy3

RANGE_CALIBRATED = True       # 2026-12-06: THREE tape points on this car -
                              # 1.20 m -> row 129.8, 1.60 m -> row 104.0, 2.00 m
                              # -> row 87.0 (QVGA ball-centre rows) - fitted with
                              # h = 500 mm and F_Y = 295 px pinned. rms 0.21 px
                              # (2..6 mm), and leave-one-out predicts each held-out
                              # point to within 0.45 px, so this is measured, not
                              # extrapolated. Supersedes the 2026-11-23 ten-point
                              # 346 mm sweep and the 2026-12-06 12 deg mount.
                              #        (user-confirmed 2026-12-06); no field sweep
                              #        has been run on this bracket yet. Set back to
                              #        False whenever the camera bracket moves.

GROUND_RANGE_MIN_MM = 150.0   # mm   | 50..400 | nearer than this the camera is
                              #        inside its own blind zone anyway.
                              #        MEASURED 2026-11-23: the roller brush hides
                              #        everything nearer than ~1090 mm (its top edge
                              #        sits at VGA row ~380, and the bottom row 480
                              #        is only 709 mm out). The ball stops being
                              #        visible at about 1200 mm, which is why the
                              #        arrive row has to be at ~352, not at 348.
GROUND_RANGE_MAX_MM = 6000.0  # mm   | 2000..10000 | further out the row error
                              #        grows without bound as v -> V_HORIZON_PX


# ---------------------------------------------------------------------------
# 5. EXPECTED RANGE  (used only to tag output as in-range / out-of-range)
# ---------------------------------------------------------------------------

FIELD_HALF_SIZE_MM = 1500     # mm   | MEASURE IT | half of the longer field side.
                              #        The scheme only works when
                              #          detectable range >= FIELD_HALF_SIZE_MM
                              #        This is risk R1 in the design document

D_MAX_TARGET_MM = FIELD_HALF_SIZE_MM   # mm | derived | the range that must be met


# ---------------------------------------------------------------------------
# 6. OUTPUT / DEBUG
# ---------------------------------------------------------------------------

PRINT_EVERY_FRAME = True      # none | True / False | one line per frame.
                              #        Set False for long unattended runs
STATS_WINDOW_FRAMES = 100     # frames | 20..1000 step 20 | how often to print the
                              #        hit-rate summary
DRAW_OVERLAY = True           # none | True / False | draw on the IDE frame buffer.
                              #        Set False when running headless to save CPU
DRAW_BAND = True              # none | True / False | outline the searched band
GC_PERIOD_FRAMES = 60         # frames | 10..500 step 10 | manual garbage collect
                              #        interval to keep memory flat


# ---------------------------------------------------------------------------
# 6b. FLASH LOGGING  (so a test run can be analysed afterwards)
# ---------------------------------------------------------------------------
# The IDE terminal is NOT saved anywhere, so a run is lost the moment you stop
# it. This writes a CSV onto the board's own flash (F:\) instead. Read it back
# with vision_midline_latest/pc/analyse_log.py on the PC - that tool is header
# driven, so it reads whichever script wrote the CSV (onboard/ballv3.py today).

LOG_TO_FLASH = True           # none | True / False | write a CSV during the run
LOG_FLUSH_EVERY = 5           # frames | 1..100 step 1 | flush interval. Keep it
                              #        small: an interrupted run only loses the
                              #        rows written since the last flush
LOG_MAX_ROWS = 30000          # frames | 1000..100000 step 1000 | hard cap so a
                              #        forgotten run cannot fill the flash
                              #        (30k rows is roughly 1.5 MB)

# Where to write it. ABSOLUTE paths only - a relative name depends on the
# current working directory, which differs between "run from the IDE" and
# "run at power-on", and that is exactly how a log ends up somewhere you
# cannot find it. The logger tries each candidate in order and prints which
# one actually worked, so there is never any doubt.
LOG_PATH_CANDIDATES = (
    "/flash/probe_log.csv",     # board flash, what shows up as F:\ on the PC
    "/probe_log.csv",           # some firmware exposes flash at the root
    "/sd/probe_log.csv",        # SD card, only if one is fitted
    "probe_log.csv",            # last resort: current directory
)


# NOTE ON THE BOARD FILE NAME
#   Do NOT save this probe as F:\main.py unless you want it to run untethered.
#   MicroPython auto-runs main.py at power-on, and this probe prints ~30 lines
#   per second - that floods USB serial and OpenMV IDE can no longer connect.
#   Name the board copy "probe.py" and start it with the IDE Run button.


# ---------------------------------------------------------------------------
# 7. RESERVED - UART OUTPUT  (not used by the probe, kept here from the start)
# ---------------------------------------------------------------------------

UART_ENABLED = False          # none | True / False | off during vision debugging
UART_ID = 2                   # none | 1..6 | USART2 is the free port in the
                              #        factory firmware (see README)
UART_BAUD = 115200            # bps  | fixed | 8N1
UART_PERIOD_MS = 50           # ms   | 20..500 step 10 | send period
UART_MODE = "ASCII"           # none | ASCII / BINARY | packet format


# ---------------------------------------------------------------------------
# 8. RESERVED - COLOUR DETECTION  (deliberately NOT used in this probe)
# ---------------------------------------------------------------------------
# Kept here so that re-enabling colour later is a single flag flip rather than
# an archaeology exercise. Values below are UNCALIBRATED placeholders.

ENABLE_COLOR_DETECTION = False  # none | True / False | the probe runs shape-only

# LAB thresholds, format (L_min, L_max, A_min, A_max, B_min, B_max).
# Must stay a list of tuples, otherwise find_blobs raises a TypeError.

# ORANGE ball. MEASURED 2026-11-08 with onboard/_labscan3.py, 40/40 frames at
# QVGA, ball core sampled from a 5x5 patch at the blob centroid and floor from
# three fixed tile patches (120 samples):
#
#   ball   A =  7..15 (mean 12)    B =  8..25 (mean 22)
#   floor  A = -5.. 0 (mean -2)    B =  0.. 4 (mean  2)
#
# The floor here is blue-grey, so its A is NEGATIVE - A is the axis that actually
# separates ball from floor, and it separates with a 7-unit gap and no overlap.
# B only has to stay permissive enough not to clip the ball's dimmer pixels.
#
# The previous bound, B >= 18, sat ABOVE the ball's own minimum of 8 and threw
# away the dimmest part of every detection. That is why a rolling ball was lost:
# the blob got thin enough to fall under the pixel floor whenever the ball turned
# away from the light or clipped a shadow, not because the colour changed.
#
# A_min = 4 sits in the middle of the 0..7 gap. The wash-basin rim (A ~ 5.5) does
# clear it, but that blob is 51x9 = aspect 5.7 and the aspect gate rejects it.
ORANGE_THRESHOLDS = [         # LAB | measured 2026-11-08, re-measure at the venue
    (0, 100, 4, 30, 6, 60),
]

# --- Adaptive chroma floor ------------------------------------------------
# WHY THIS EXISTS. The orange mask above pins the blue channel at a FIXED floor
# of 6. That floor is the reason F_X_PX moved from 280 to 295 (see the block at
# F_X_PX). On a brightly lit ball the core B is around 40, so B decays 40 -> 6
# far out along the limb and the mask lands on the true silhouette. On a dim ball
# the core B is around 19, so B decays 19 -> 6 much sooner and the mask stops
# inside the limb, shrinking the blob and under-reporting the radius.
#
# The fix is to make the floor a FRACTION OF THE BALL'S OWN core B, so the mask
# cuts at the same relative depth on the chroma profile whatever the exposure.
# The fraction is not a guess - it is solved from the same controlled experiment:
#
#   400 mm, light ON : B_core 40   correct floor  6 = 0.150 x 40   r_eq 14.71
#   400 mm, light OFF: B_core 19.5 correct floor  2.9 = 0.149 x 19.5
# The geometric radius at 400 mm with F=295 is 14.75 px, and the light-ON run
# measured 14.71 with a floor of 6. So 6 is the RIGHT floor for a bright ball, and
# 0.15 reproduces it to within 0.1 px. One coefficient fits both runs.
#
# WHY IT IS SAFE TO LET THE FLOOR DROP, which is the part that needs justifying
# because the operator's tape measure is yellow and would be a huge false blob:
#   * the floor never RISES above the tuned 6, so a bright ball - the case that
#     was already correct - is bit-for-bit unchanged;
#   * the A floor (>= 4) is what rejects the yellow tape, whose A measured around
#     0 to -5 across the frame. A does not move with illumination (14 -> 15 here),
#     so it stays a reliable discriminator and is NOT made adaptive;
#   * the table's B is around 0 to -5, so even the lowest adaptive floor (2) stays
#     above it;
#   * the floor is clamped at ADAPT_B_FLOOR so a dark or occluded frame can never
#     drive it to zero.
ADAPT_THRESHOLD = True        # bool | False = use ORANGE_THRESHOLDS verbatim
ADAPT_B_FRAC = 0.15           # | 0.05..0.40 | floor = FRAC * the ball's core B
ADAPT_B_FLOOR = 2             # | 0..8      | hard lower clamp on the adaptive floor
ADAPT_PATCH = 5               # px | 3..11 odd | side of the centroid patch that
                              #      measures core B. 5 has been the sampling size
                              #      everywhere else in this package; a 1x1 sample
                              #      rides on sensor noise and a large patch starts
                              #      averaging in the shaded limb.
ADAPT_ROI_MARGIN = 6          # px | 2..20 | how far the refined second pass may
                              #      look beyond the seed blob's bounding box.
                              #      This is what keeps a lowered floor from
                              #      finding anything that is not the ball: the
                              #      wider this gets, the more the adaptive pass
                              #      resembles an unrestricted search.

YELLOW_THRESHOLDS = [         # LAB | UNCALIBRATED | re-measure with Threshold Editor
    (60, 100, -20, 10, 30, 80),
]

WHITE_THRESHOLDS = [          # LAB | MEASURED 2026-11-08, re-measure at the venue
    (45, 100, -12, 12, -12, 12),
]
# White is the hard ball, and L is its ONLY usable axis here:
#   white ball core (9x9)  L = 34..56 (mean 47)   A = -7..2   B = -3..4
#   brightest floor (9x9)  L = 29..41 (mean 37)   A = -3..10  B =  1..16
# A and B do not separate the two at all - if anything the floor is warmer - so
# they are left wide and the roundness / aspect / area gates do the real work.
# The previous bound of 70 found NOTHING: the ball never reaches it indoors.
# The margin above the brightest floor is only about 4 L units, so this bound is
# the first thing to re-measure under venue lighting.
#
# RE-MEASURED 2026-11-08 at a known geometry (onboard/_wcal2.py): white ball on a
# table, lens plane to the ball's CENTRE 80 mm, lens centre 7 mm above the table
# plane, camera INVERTED. F_X_PX=280 predicts a 140 px silhouette. Identical on
# all three frames:
#   L >= 50 -> widest row 101 px -> F = 204   (the whole shadow side is cut away)
#   L >= 45 -> widest row 131 px -> F = 264   <-- this file's value
#   L >= 40 -> merges with the bright scene, 18317 px
#   L >= 35 -> merges harder, 30152 px
# So L = 45 with a neutral chroma window really is the sweet spot: one step
# tighter loses a fifth of the ball, one step looser loses the ball entirely.
# That is a two-sided validation, not a guess.
#
# BUT that blob is only 59 percent filled where a disc fills 78.5, because the
# shadow side falls under L. CONSEQUENCE, and it matters downstream: a radius
# derived from the AREA under-reads badly for this ball -
#   r_eq from area = 58.1 px where the geometric radius is ~66
#   so it would report that 80 mm ball as 97 mm, a 21 percent error.
# USE THE BOUNDING BOX WIDTH (or a circle fit), NOT blob.pixels, to get a range
# from a white ball. The orange ball has no such problem: its silhouette is
# complete (roundness 0.97) and its area is trustworthy.
#
# Note also that this measurement cannot calibrate F_X_PX itself. With a chunk
# of the silhouette missing, 264 is this ball's detection bias, not a better
# constant. The orange ball is the trustworthy calibration target.
#
# SECOND DISTANCE (onboard/_wcal3.py), white ball at 150 mm, same setup:
#   cfg blob px 2472..2545, rect (146,106,72,68), roundness 0.67
#   widest row 68 px, bbox width 72 px, r_eq 28.4, geometric size 74.7 across
# Put beside the 80 mm run, the two estimators separate cleanly:
#   F from the AREA : 232 and 212  <- 9 percent apart from each other, and
#                                     18..24 percent below the true 280
#   F from the BBOX : 266 and 270  <- 1.5 percent apart, 4 percent below 280
# The bbox is both more accurate and far more stable, so use it. The residual
# 4-5 percent is the permanently clipped shadow side, and it is LIGHTING
# dependent: a venue with more diffuse light would clip less. Do NOT bake a
# scale factor in - re-measure instead of assuming.
#
# The real fix is not a constant at all. The centre-row scanline shows the
# ball's shadow side still sits well above the table (L ~36 against ~13), so
# the silhouette edge IS there; a GLOBAL L bound just cannot see it because the
# table's own bright patches clear the same bound. A local/adaptive threshold
# (or an edge finder along the centroid row, using the midpoint between the
# local background and the ball's peak) would recover the whole disc. Until
# then, treat a white ball's range as good to about 5 percent at best.

MIN_BLOB_PIXELS = 18          # px   | 4..200 step 2 | smallest blob accepted
MIN_BLOB_AREA = 24            # px^2 | 4..400 step 4 | smallest bounding box area


# ---------------------------------------------------------------------------
# 9. BALL TRACKER  (colour cue + live contour; see onboard/track_ball.py)
# ---------------------------------------------------------------------------
# Colour is the cue here, and that is a MEASURED choice, not an inheritance.
# On the bench the orange ball was found by its LAB blob in 12/12 frames at a
# rock-steady (161,141). On those same frames the shape cue's best circle was a
# wash-basin rim scoring 1081 - STRONGER than the ball's own 790 - so no single
# CIRCLE_THRESHOLD accepts the ball without also accepting the rim.
#
# Areas are in pixels at QVGA. A 40 mm ball presents roughly 65 px of area at
# 2 m, so the band below only has to reject walls and specks, not grade distance.

TRACK_AREA_MIN_PX = 12        # px   | >= 4     | below this it is speckle
TRACK_AREA_MAX_PX = 4000      # px   | >= 100   | above this it is furniture.
                              # RAISED from 400 on 2026-11-09. 400 was set when the
                              # closest measured ball was 341 px at 50 cm, which
                              # left almost no headroom: a blind range test found
                              # the ball at 434 px and gather() SILENTLY DISCARDED
                              # IT - the gates are applied before anything is
                              # reported, so the failure looked like "no ball in
                              # frame" rather than "ball too big". Any time the
                              # ball is brought closer than about 50 cm it grows
                              # past the old bound.
                              #
                              # Why 1200 is safe, and the reason the bound was
                              # never doing the work anyway: the two measured
                              # false positives this package was built around are
                              #   trousers, 2033 px, roundness 0.38
                              #   floor blob, 828 px, roundness 0.31
                              # and BOTH are already rejected by TRACK_ROUNDNESS_MIN
                              # = 0.50. Raising the area bound to 1200 admits the
                              # 828 px floor blob on area alone, and the roundness
                              # gate still throws it out - which is exactly the
                              # check that should be doing that job. 1200 also
                              # caps a genuine runaway: it is the ball at about
                              # 24 cm, closer than the car should ever be.
                              # If the roundness gate is ever loosened, revisit this.
                              #
                              # RAISED 1200 -> 4000 on 2026-11-22. The 1200 bound
                              # was sized for the CAR ("the ball at about 24 cm,
                              # closer than the car should ever be"), but
                              # demo/demo_track_live.py is a HAND-HELD demo: the
                              # operator holds the balls 15..30 cm from the lens, so
                              # a 40 mm ball measures 1215 px at 30 cm and 2734 px
                              # at 20 cm. Both balls were rejected before anything
                              # was reported - the exact silent failure that the
                              # 400 -> 1200 raise fixed, one step further in.
                              # 4000 is the ball at 16.6 cm. The rejections the
                              # bound used to supply are carried by
                              # TRACK_ROUNDNESS_MIN, TIGHTENED 0.50 -> 0.72 the
                              # same day (trousers 0.34..0.38, floor blob 0.31),
                              # so 4000 admits only blobs roundness already
                              # refuses - the division of labour this note asks for.
                              #        MEASURED 2026-11-08: a trouser leg in shot
                              #        produced a 2033..2223 px blob at roundness
                              #        0.34..0.38, which the old limit of 4000
                              #        admitted. A ball at the 0.8 m working
                              #        distance measures 66..78 px, so 400 still
                              #        leaves room down to roughly 0.35 m.
TRACK_ROUNDNESS_MIN = 0.72    # -    | 0.1..0.9 | MEASURED 2026-11-08 with the
                              #        corrected orange threshold: the ball scored
                              #        0.68..0.99 across 30 frames while the
                              #        trouser leg scored 0.34..0.38. 0.50 sits in
                              #        that gap. Was 0.35, which the leg cleared.
TRACK_ASPECT_MAX = 1.6        # -    | 1.2..4.0 | reject long thin blobs; the
                              #        basin rim measured 25x9 = 2.8
TRACK_MAX_JUMP_PX = 60        # px   | 10..320  | a blob further than this from
                              #        the prediction is a different object
TRACK_SMOOTH = 0.55           # -    | 0.1..1.0 | centroid smoothing, 1.0 = raw
TRACK_MAX_MISS = 6            # frames | 0..60  | coast this long through a miss
# Track-before-detect confirmation. A new target must be detected on this many
# CONSECUTIVE frames before it is drawn or reported, and an unconfirmed target is
# retired after a single miss instead of coasting.
#
# MEASURED 2026-11-08 on the two-ball scene: three phantom orange targets
# appeared at (291,22), (18,172) and (94,215) at ball scale and roundness above
# 0.50, but each was a SINGLE-FRAME blip that then coasted. The real orange ball
# was detected on 30/30 frames. Confirmation separates those two cases without
# touching the area or roundness gates.
TRACK_MIN_HITS = 5            # frames | 1..10   | 1 disables confirmation
TRACK_DECAY = 0.75            # -    | 0.1..1.0 | velocity decay while coasting
TRACK_TRAIL_LEN = 10          # frames | 0..60  | past centroids kept for the
                              #        track trail drawn in the preview
TRACK_TRUE_CONTOUR = True     # none | True/False | walk a binary mask for a
                              #        pixel-accurate outline (measured 1 ms,
                              #        and its pixel count matched blob.pixels
                              #        to within 1 px)


# ---------------------------------------------------------------------------
# DERIVED HELPERS
# ---------------------------------------------------------------------------
# R2: things that are computed from parameters live here as functions, so that
# two scripts can never disagree about them.

def midline_band_roi():
    """Return the searched rectangle (x, y, w, h), clipped to the frame."""
    half = MIDLINE_HALF_WIDTH_PX
    x = MIDLINE_U_PX - half
    w = 2 * half
    y = BAND_TOP_PX
    h = BAND_BOTTOM_PX - BAND_TOP_PX

    x = max(0, min(int(x), FRAME_WIDTH - 1))
    w = max(1, min(int(w), FRAME_WIDTH - x))
    y = max(0, min(int(y), FRAME_HEIGHT - 1))
    h = max(1, min(int(h), FRAME_HEIGHT - y))
    return (x, y, w, h)


def rows_on_cal_frame(row_px, frame_height=0):
    """Map a row measured on a frame of frame_height onto the VGA cal frame.

    The ground-plane constants are quoted at CAL_FRAME_HEIGHT. A different
    readout of the same lens sees the same angles at proportionally scaled
    rows, so a row scales with the frame height. None if the input is unusable.
    """
    if row_px is None:
        return None
    fh = float(frame_height) if frame_height else float(CAL_FRAME_HEIGHT)
    if fh <= 0.0:
        return None
    return float(row_px) * (float(CAL_FRAME_HEIGHT) / fh)


def row_to_range_mm(row_px, height_mm, frame_height=0):
    """Distance to a point height_mm below the lens, from its image row.

        d = height_mm (F_Y cos t - u sin t) / (u cos t + F_Y sin t)
          = height_mm (F_Y - u tan t) / (u + F_Y tan t),   u = v - v_centre

    EXACT tilted-plane projection (2026-12-06). It replaces the paraxial form
    height_mm * F_Y_PX / (v - V_HORIZON_PX), which is 5.7% high at 1.0 m and
    8.6% high at the bottom row on the 500 mm / 12 deg mount (see the section 4B
    note). Both forms agree at the horizon and at the image centre.

    Returns None when the row is at or above the horizon (u at or above
    -F_Y tan t: the point is at infinity, or the tilt is wrong), when the row is
    so far below the centre that the projection has no ground solution, or when
    the input is unusable.
    """
    v = rows_on_cal_frame(row_px, frame_height)
    if v is None:
        return None
    c = 0.5 * float(CAL_FRAME_HEIGHT)
    u = v - c
    num = float(height_mm) * (F_Y_PX - u * TILT_TAN)
    den = u + F_Y_PX * TILT_TAN
    # 0.5 px of row is the horizon's own resolution: closer than that the
    # projection is at infinity and the answer would be a meaningless huge
    # number. V_HORIZON_PX and TILT_TAN are stored to 7 digits, so they do not
    # cancel exactly and without this tolerance the horizon row would return
    # ~1e6 mm instead of None on the 19.7 deg mount.
    if num <= 0.0 or den <= 0.5:
        return None
    return num / den


def ground_range_mm(v_px, frame_height=0):
    """Distance to a point that lies ON THE FLOOR (a ground row).

    Use this for a row already known to be on the floor, e.g. the brush line:
        ground_range_mm(BRUSH_TOP_VGA) is how far in front of the lens the car
    actually stops.
    """
    return row_to_range_mm(v_px, CAM_HEIGHT_MM, frame_height)


def ball_centre_range_mm(cy_px, frame_height=0):
    """Distance to a ball on the floor, from its CENTRE row. None if unusable.

    The live path uses this. Pass the tracker's cy and the working frame height
    (img.height()).
    """
    return row_to_range_mm(cy_px, CAM_HEIGHT_MM - BALL_CENTRE_MM, frame_height)


def range_mm_to_row(d_mm, height_mm, frame_height=0):
    """Inverse of row_to_range_mm: the row a point at d_mm must sit on.

    Solving d = h(F - u tan t)/(u + F tan t) for u gives
        u = F (h - d tan t) / (d + h tan t)
    i.e. the same exact model read backwards; the two cannot drift apart.
    """
    if d_mm is None or d_mm <= 0.0:
        return None
    h = float(height_mm)
    d = float(d_mm)
    u = F_Y_PX * (h - d * TILT_TAN) / (d + h * TILT_TAN)
    v = 0.5 * float(CAL_FRAME_HEIGHT) + u
    fh = float(frame_height) if frame_height else float(CAL_FRAME_HEIGHT)
    return v * (fh / float(CAL_FRAME_HEIGHT))


def range_mm_to_centre_row(d_mm, frame_height=0):
    """The row a ball at d_mm must show once the camera is calibrated."""
    return range_mm_to_row(d_mm, CAM_HEIGHT_MM - BALL_CENTRE_MM, frame_height)


def ground_range_mm_to_row(d_mm, frame_height=0):
    """The row on the floor at d_mm (e.g. to derive an arrival line from a
    wanted stopping distance instead of pushing the ball to the brush)."""
    return range_mm_to_row(d_mm, CAM_HEIGHT_MM, frame_height)


def range_calibrated():
    """True once V_HORIZON_PX has been fitted on THIS car."""
    return bool(RANGE_CALIBRATED)


def radius_px_to_distance_mm(r_px):
    """LEGACY, OFFLINE SIMULATOR ONLY. No live code may call this.

        2026-11-23: the live path (demo/demo_track_drive.py and
        onboard/ballv3.py) moved to the ground-plane model above. This function
        survives only because pc/sim, pc/v3_scene.py and pc/bench_balls.py
        invent their ball rows (v3_scene: r_px = f_x * R / d_mm, cy hand
        written per scene) and therefore have no ground geometry to invert.
        Delete it in the same commit that gives the simulator a ground plane.
        pc/verify_ground_range.py fails if a live file calls it.

        d = BALL_RADIUS_MM * F_X_PX / r_px    (radius only: no height, no tilt)
    """
    if r_px is None or r_px <= 0.0:
        return None
    return BALL_RADIUS_MM * F_X_PX / r_px


# ---------------------------------------------------------------------------
# 10. V3 MULTI-BALL DETECTOR  (occlusion-aware, illumination-normalised)
# ---------------------------------------------------------------------------
# WHY A NEW DETECTOR RATHER THAN MORE TUNING OF SECTION 9
# -------------------------------------------------------
# Section 9 finds balls BY COLOUR: a LAB threshold produces blobs, and shape
# gates (roundness / aspect / area) throw the non-balls away. That design has
# four hard limits, and all four were observed on the real rig:
#
#   (a) Two touching balls of the SAME colour are ONE connected component. No
#       post-filter can split them, so the second ball is not merely missed -
#       it is invisible, and the first ball's area (hence range) is wrong.
#   (b) A PARTIALLY OCCLUDED ball is a crescent. Its roundness falls and its
#       bbox shrinks, so the roundness/aspect/area gates delete it.
#   (c) An OCCLUDED bal's visible region is not a disc, so r_eq = sqrt(A/pi)
#       under-reads, and the range over-reads. The error scales with occlusion.
#   (d) Every colour bound is absolute, so illumination changes move the mask
#       INTO the ball (or off it). White already has only ~4 L units of margin.
#
# The deeper problem is that the glossy table gives every ball a SPECULAR TWIN
# directly beneath it, in the same colour. Colour therefore cannot separate a
# ball from its own reflection - measured on M500_QVGA.jpg and cal2_0.jpg in
# .workbuddy/. That is why the height of a ball's bounding box is unusable
# (documented at F_X_PX above) and it is the real reason to stop relying on
# blob geometry.
#
# WHAT V3 DOES INSTEAD: shape-first.
#   * Segmentation is deliberately PERMISSIVE (high recall) and its bounds are
#     derived from the frame's OWN statistics, so lighting only moves the
#     operating point, never the design.
#   * Every candidate is then VERIFIED against a circle model: the perimeter is
#     sampled and the fraction that carries a consistent radial edge is the
#     support score. A partially hidden ball still has a clean arc; a specular
#     smear, the tape measure and furniture do not.
#   * Tangled same-colour components are split GEOMETRICALLY. The component's
#     outline is traced and cut at its concave corners, so each convex run is
#     one ball's visible arc; fitting a circle to that run recovers the ball
#     even when its CENTRE is covered by its neighbour, because the fit uses the
#     arc, not the blob. A distance transform adds seeds where the corners are
#     too shallow to cut on.
#   * The centre and radius of an occluded ball come from the FITTED CIRCLE, not
#     from the blob, so r_px stays unbiased and the range formula keeps working.
#
# Runtime numbers below are seed values for the offline benchmark, not measured
# field optima. Re-run pc/bench_balls.py after changing any of them.

V3_ENABLED = True             # none | True/False | use the V3 detector at all

# --- how many balls, and how hard to cap --------------------------------
V3_MAX_BALLS = 12             # balls | 1..64 | report at most this many. NOT a
                              #        detector limit: it only bounds the work a
                              #        crowded frame can cause. The old code's
                              #        MAX_TARGETS=6 silently hid the 7th ball.
V3_MAX_SEEDS = 48             # seeds | 6..200 | candidate circles verified per
                              #        frame, strongest first. Bounds worst-case
                              #        CPU when the floor is busy.

# --- stage 1: seed circles from the C-implemented Hough ------------------
# The firmware's find_circles takes ONE absolute accumulator threshold, but a
# circle's magnitude grows with its radius (measured: magnitude is the SUM of
# the Sobel magnitudes of the circumference pixels, about 8*pi*r*C - see 2.3).
# A single threshold is therefore always wrong at one end of the range. V3
# searches the radius range in TIERS and gives each tier the threshold that
# corresponds to ONE physically meaningful number: the weakest edge contrast,
# in gray levels, that we are willing to call a ball edge.
V3_SEED_C_REQ = 5.0           # gray | 2..30 step 0.5 | required edge contrast.
                              #        This is the knob that replaces the old
                              #        hand-fitted CIRCLE_THRESHOLD guess.
V3_SEED_K = 25.1327           # none | derived | 8*pi, the per-gray-level
                              #        magnitude of a unit-contrast circle at
                              #        r=1. Do not hand edit.
V3_SEED_TIERS = 3             # tiers | 1..5 | radius tiers for the Hough seed
                              #        search. 1 reproduces the old behaviour.
V3_SEED_X_STRIDE = 2          # px | 1..8 | Hough x sampling step
V3_SEED_Y_STRIDE = 1          # px | 1..8 | Hough y sampling step
V3_SEED_MARGIN_FRAC = 0.35    # none | 0.1..1.0 | Hough NMS margins as a fraction
                              #        of the searched radius, so they track the
                              #        tier instead of being absolute pixels.
                              #        The defaults of 10 are what makes two balls
                              #        closer than 10 px collapse into one circle.
V3_SEED_R_STEP = 2            # px | 1..4 | Hough radius quantum

# --- stage 2: per-candidate arc support (the occlusion-tolerance core) ---
V3_ARC_SAMPLES = 48           # angles | 12..96 | perimeter samples per circle
V3_ARC_BAND_PX = 3            # px | 1..6 | radial search half-width per sample.
                              #        It has to cover the seeder's radius error: at
                              #        r = 12 px a coarse Hough tier can be 3 px out,
                              #        and an edge outside the band cannot be found.
V3_MIN_ARC_FRAC = 0.25        # fraction | 0.05..0.6 | shortest visible arc that can still
                              #        pin a radius, as a fraction of the perimeter. The
                              #        published arc-based detectors converge on the same
                              #        order: EDCircles treats 25 percent as a candidate,
                              #        arc-support line segments demand 165 degrees, and
                              #        CMM practice wants a right angle. Below this the
                              #        circle is reported but its radius is not trusted.
V3_NORM_SPAN = 60.0           # gray | 20..160 | the frame p10..p90 spread that
                              #        V3_ARC_C_MIN is quoted for. A frame with a smaller
                              #        spread - a dimmer room, a shadowed floor - scales
                              #        the required step down in proportion, so the one
                              #        absolute grey level in the detector becomes a
                              #        relative one. MEASURED: with a fixed floor, a
                              #        rendered scene at gain 0.28 produced no detections
                              #        at all, while the same geometry at gain 1.0
                              #        produced a perfect one.
V3_NORM_MIN = 0.35            # fraction | 0.1..1.0 | floor on that scaling. It cannot
                              #        go to zero, or in a nearly black frame the noise
                              #        alone would satisfy the contrast test. A quarter
                              #        of the nominal step is a compromise that has to be
                              #        checked against the measured sensor noise on the
                              #        board - onboard/ballv3_selftest.py prints it.
V3_ARC_C_MIN = 3.0            # gray | 1..20 | minimum radial step magnitude for a hit,
                              #        quoted for a frame whose p10..p90 spread is
                              #        V3_NORM_SPAN.
                              #        Independent of illumination by construction: it is
                              #        a LOCAL contrast, so a uniformly dimmer frame does
                              #        not move it. It must stay above the local sensor
                              #        noise or every pixel fakes a step - the measured
                              #        noise floor on this board sets the real value, see
                              #        onboard/ballv3_selftest.py.
V3_ARC_SUPPORT_MIN = 0.42     # fraction | 0.15..0.95 | required visible-arc
                              #        fraction. 0.42 is the measured floor for a
                              #        ball that is 58 percent hidden - the
                              #        deep-occlusion case in bench_balls.py.
V3_ARC_SIGN_AGREE_MIN = 0.60  # fraction | 0.5..1.0 | pole purity: the fraction
                              #        of verified angles that share the majority edge
                              #        polarity. MEASURED, all at the true seed:
                              #          a rendered sphere at its true radius   0.94
                              #          the SAME sphere fitted at the wrong radius 0.75
                              #            (which is why an earlier draft removed this
                              #             gate - it was gating a broken edge rule)
                              #          a MERGED two-ball blob's midpoint circle 0.50
                              #          a disc whose polarity flips halfway   0.50
                              #          the glossy table's blurred twin      0.72-0.85
                              #        So it separates a real ball from the merged-blob
                              #        phantom and from a polarity flip, and mostly from a
                              #        reflection. It is the one gate that does, because
                              #        resid measures the opposite thing.
V3_ARC_RESID_MAX_PX = 4.0     # px | 0.3..8.0 | rms of the radial offsets about the
                              #        final fitted circle. THREE MEASUREMENTS SET IT:
                              #        a flat synthetic disc scores 0.78 (each offset is
                              #        a whole pixel - see pc/verify_ballv3.py); a shaded
                              #        sphere on a rendered scene scores 1.5 to 1.7,
                              #        because its silhouette is a smooth ramp about 3 px
                              #        wide and the step position wanders within it; and
                              #        the glossy table's blurred twin also scores about
                              #        1.7. At the 1.8 this gate started at, it was
                              #        rejecting real balls while passing reflections,
                              #        which is backwards.
                              #        MEASURED AT THE TRUE SEED of a rendered sphere: centre
                              #        exact, r exact, support 1.00, sign 0.94, and resid
                              #        3.22 - the worst number in the row, on a perfect
                              #        fit. So this gate now only catches a grossly bad
                              #        fit; it CANNOT separate a ball from its reflection
                              #        and must not be asked to. Do not read a low resid as
                              #        evidence of a ball: a blurred reflection scores 1.7.

# --- stage 3: circle refinement from the visible arc --------------------
V3_FIT_ITERS = 3              # iterations | 1..8 | reweight-and-refit passes
V3_FIT_OUTLIER_PX = 1.8       # px | 0.5..5.0 | radial residual above this is
                              #        dropped before the next fit. This is what
                              #        keeps the occluder's own edge, and the
                              #        table reflection's edge, from dragging the
                              #        fitted centre.

# --- stage 4: splitting a tangled same-colour component -----------------
V3_SPLIT_MIN_PIXELS = 90      # px | 20..2000 | try to split a component from
                              #        this size up (QVGA-equivalent). Small
                              #        components can only be one ball.
                              #        The distance transform runs on that same
                              #        component ROI, so V3_COMP_MAX_DIM bounds it.
V3_SPLIT_PEAK_SEP_FRAC = 0.70 # none | 0.3..1.2 | two distance-transform peaks
                              #        closer than this times the peak radius are
                              #        the same ball, not two.
V3_SPLIT_MIN_PEAK_FRAC = 0.45 # none | 0.2..1.0 | a peak must be at least this
                              #        fraction of the component's largest peak
                              #        radius to become a ball.

# NOTE ON A STAGE THAT IS NOT HERE. An earlier draft of V3 had a separate
# assignment/refit pass that fitted every circle in a pile JOINTLY. It was
# dropped after measuring that the convex-run fit above already recovers a ball
# whose centre is covered by a same-colour neighbour (the run is 200 degrees of
# arc in that geometry, and a 200 degree fit is not biased). The parameters that
# belonged to it were removed with it, rather than left here as knobs that turn
# nothing - the same reason pc/verify_ballv3.py asserts that every V3_* name is
# referenced by the detector.

# --- stage 6: illumination virtual-AGC ---------------------------------
# The real fix for "the venue is brighter/darker than the bench" is to hold the
# EXPOSURE, not the threshold. V3 nudges exposure towards a target median so
# that the gray-level contrast of a ball stays roughly constant, and falls back
# to relative thresholds when the exposure is already at its limit.
V3_AGC_ENABLE = True          # none | True/False | software auto-exposure
V3_AGC_TARGET_P50 = 96        # gray | 20..200 | wanted frame median luminance
V3_AGC_TOL = 18               # gray | 2..60 | dead band, so it cannot hunt
V3_AGC_STEP = 1.35            # ratio | 1.05..2.0 | exposure multiplier per frame
V3_AGC_EXPOSURE_MIN = 2000    # us | 500..20000 | never go below this
V3_AGC_EXPOSURE_MAX = 40000   # us | 10000..120000 | never go above this

# --- stage 7: colour label, relative to the frame ----------------------
# A ball's LAB is not a constant, but the frame's own background is a good
# reference for it, so the label is decided by CONTRAST against the frame, not
# by absolute bounds. Chroma (A,B) is the stable axis: measured on 2026-11-09 a
# lamp toggle moved the orange ball's A by 1 unit and its B by 21.
V3_COLOUR_A_MARGIN = 7.0      # LAB units | 2..30 | A must exceed the frame's own
                              #        median A by this much to be "orange".
V3_COLOUR_B_MARGIN = 8.0      # LAB units | 2..40 | ... and B by this much for
                              #        "yellow" rather than "orange".
V3_COLOUR_WHITE_REL = 0.55    # none | 0.2..0.95 | "white" is L at least this
                              #        fraction of the way from the frame median
                              #        to the frame 90th percentile.
V3_COLOUR_PATCH = 3           # px | 1..9 odd | half side of the LAB patch, so
                              #        the sample is 7x7 by default.

# --- stage 8: de-duplication ------------------------------------------
V3_DEDUP_FRAC = 0.60          # none | 0.2..1.5 | two candidates whose centres are
                              #        closer than this times the larger radius
                              #        are the same ball. The old code could not
                              #        do this at all: the two colour sets were
                              #        independent, so one ball could be reported
                              #        twice, once per set.

# --- stage 8b: identity across frames ---------------------------------
# Single-frame detection cannot recover a wholly hidden ball; association is
# what stops an occlusion from destroying what was already known. The TRACK_*
# block above supplies the smoothing, coasting and confirmation policy - these
# two are the terms the old colour-keyed matching did not have.
V3_TRACK_R_FRAC = 0.45        # fraction | 0.1..1.0 | two observations whose radii
                              #        differ by more than this fraction of the
                              #        larger one are different balls. Without
                              #        this term a same-colour pair 12 px apart can
                              #        swap identities, and the range that gets
                              #        reported then belongs to the other ball.
V3_TRACK_COLOUR_PENALTY = 25. # px | 0..200 | added to the matching cost when the
                              #        colours disagree, so that one frame of
                              #        misclassified colour does not spawn a
                              #        duplicate target - a penalty rather than a
                              #        veto, because a single bad frame must not be
                              #        able to break a track.

# --- stage 8c: the glossy table's mirror image -------------------------
# The one false positive that no colour rule and no blob geometry can remove:
# every ball on the polished table has a specular twin directly below it, same
# colour, almost the same size, and it verifies as a circle because it IS one.
# Only the RELATIONSHIP between the pair is deterministic, so the rule needs two
# circles and never touches an isolated one.
V3_MIRROR_ENABLED = True      # none | True/False | apply the mirror-pair rule
V3_MIRROR_DY_FRAC = 2.10      # none | 1.4..3.2 | the twin sits this many ball radii
                              #        below the ball. MEASURED on the rendered
                              #        glossy scene: 22.1 to 23.7 px against a
                              #        predicted 24.8 at r = 11.8, because a
                              #        partial arc biases the twin's own centre up.
V3_MIRROR_DY_TOL = 0.55       # fraction | 0.2..1.2 | tolerance on that distance,
                              #        as a fraction of the ball's radius.
V3_MIRROR_DX_FRAC = 0.35      # fraction | 0.05..1.0 | the twin is almost directly
                              #        below, so the horizontal offset is a small
                              #        fraction of a radius. This is what keeps two
                              #        real balls side by side out of the rule.
V3_MIRROR_R_FRAC = 0.40       # fraction | 0.1..1.0 | the twin is about the same
                              #        size as the ball.

# --- stage 9: final gates ---------------------------------------------
V3_FIT_R_STEP_MAX_PX = 2.0   # px | 0.5..8.0 | most the fitted radius may change in
                              #        ONE refinement iteration. Without it the loop
                              #        feeds itself: a bigger circle samples further out,
                              #        finds an edge belonging to something else there,
                              #        and grows again.
V3_ARC_BIAS_NOTE = 1.0        # px | documentation only, NOT consumed by the detector -
                              #        it is the measured inward bias of the edge estimate.
                              #        A matte ball's silhouette is a smooth ramp about
                              #        3 px wide, so the strongest step sits roughly one
                              #        pixel inside the true silhouette. F_X_PX = 295 was
                              #        calibrated against the OLD mask-based radius, so if
                              #        V3's radius reads systematically small then the range
                              #        reads systematically far. Read the radius column of
                              #        pc/bench_balls.py before trusting the range law.
V3_FIT_R_MAX_FRAC = 0.35      # fraction | 0.1..1.0 | the fitted radius may differ
                              #        from the seed radius by at most this fraction.
                              #        This is the safeguard that replaced the
                              #        pole-consistency gate: a seed sitting on a
                              #        straight edge, a shadow line or the tape measure
                              #        has no reason to be within a third of a radius of
                              #        a real ball's silhouette.
V3_CONF_MIN = 0.30            # fraction | 0.05..0.95 | report a ball only at or
                              #        above this confidence, defined as
                              #        support * sign_agree. It is deliberately BELOW
                              #        the product of the two single gates
                              #        (0.42 * 0.78 = 0.33), so it is not doing the
                              #        work - its job is to stop a future edit from
                              #        loosening BOTH single gates and still concluding
                              #        "verified". One guard per independent failure.
V3_R_MIN_PX = 2.0             # px | 1..12 | radius below this is quantisation,
                              #        not a ball (see the F_X_PX block: at 2 m a
                              #        ball is r = 2.8 px)
V3_R_MAX_PX = 60.0            # px | 10..160 | radius above this is furniture


# ---------------------------------------------------------------------------
# DERIVED HELPERS
# ---------------------------------------------------------------------------
# R2: things that are computed from parameters live here as functions, so that
# two scripts can never disagree about them.


def v3_seed_threshold(r_px):
    """Hough accumulator cut-off for a circle of radius r_px.

    The firmware sums the Sobel magnitudes of the circumference pixels, so for
    a unit-contrast edge the score is about 8*pi*r (see section 2.3 of the
    README). Dividing the wanted contrast out of that gives a threshold that is
    comparable at every radius, which a single absolute number never is.
    """
    return V3_SEED_K * float(r_px) * float(V3_SEED_C_REQ)


def v3_seed_tiers():
    """Radius tiers for the seed search, as (r_lo, r_hi, threshold) triples.

    Geometric spacing, so each tier covers the same RATIO of range and the
    number of tiers does not have to be re-chosen when the range changes.
    """
    lo = max(1.0, float(CIRCLE_R_MIN_PX))
    hi = max(lo + 1.0, float(CIRCLE_R_MAX_PX))
    n = max(1, int(V3_SEED_TIERS))
    ratio = (hi / lo) ** (1.0 / n)
    out = []
    r = lo
    for _ in range(n):
        r_next = min(hi, r * ratio)
        r_eff = (r * r_next) ** 0.5
        out.append((int(round(r)), int(round(r_next)),
                    int(round(v3_seed_threshold(r_eff)))))
        r = r_next
    return out


# Parameters used by the arc / outline stages. Kept apart from the block above
# because each one exists for a specific geometric reason, spelled out here.

V3_FIT_BAND0_PX = 4           # px | 1..8 | radial search half-width on the FIRST
                              #        refinement pass. Wider than the steady-state
                              #        band because the seed radius can be off by a
                              #        couple of pixels (a crescent's centroid is
                              #        not its centre), and a band that does not
                              #        reach the real edge finds nothing to fit.
V3_FIT_MAX_MOVE_PX = 6.0      # px | 1..40 | a refinement that moves the centre
                              #        further than this is not a refinement, it is
                              #        a different circle - reject and keep the seed.
                              #        Stops a false seed from migrating onto a real
                              #        ball's edge and stealing its identity.

V3_OUTLINE_K = 3              # px | 1..10 | half-window used to estimate the turn
                              #        direction along a traced outline. 1 rides on
                              #        the pixel staircase (a digitised circle is
                              #        locally straight), so it must be > 1.
V3_OUTLINE_MIN_RUN = 8        # samples | 3..60 | an outline run shorter than this is
                              #        a corner, not an arc, and is not fitted.
V3_OUTLINE_MIN_ARC = 0.20     # fraction | 0.05..0.8 | a fitted run must cover at
                              #        least this fraction of the circle it claims.
                              #        This is what rejects a straight edge: any
                              #        three points fit SOME circle, but a straight
                              #        edge only ever covers a tiny arc of it.

V3_COMP_MAX_DIM = 140         # px | 32..320 | largest component bounding box side
                              #        whose pixels are walked in Python. A component
                              #        bigger than this is furniture or the whole
                              #        floor; it is rejected on cheap C-computed
                              #        fields rather than traced. This is the one
                              #        place where V3 trades recall for a bounded
                              #        runtime, and it is stated rather than hidden.
V3_COMP_MIN_ROUNDNESS = 0.12  # none | 0.0..0.8 | cheap pre-screen for an oversized
                              #        component. A 12 percent roundness floor is
                              #        very loose on purpose: it exists to drop the
                              #        floor itself, not to grade balls.

V3_DT_MIN_PEAK_PX = 2.0       # px | 1..20 | a distance-transform peak is only a
                              #        seed if the inscribed disc there is at least
                              #        this big. Smaller peaks are the gaps between
                              #        two balls, not balls.
