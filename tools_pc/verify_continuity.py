"""verify_continuity.py - numeric proof that the 2026-12-11 continuity gate works.

Run:  python -B verify_continuity.py

Loads the REAL driver on stubs (driver_loader) and drives its REAL
update_tracks() with synthetic candidates.  No hardware, no camera.

The claim being tested is the operator's: the locked point must be CONTINUOUS
from frame to frame, and a tracker that enforces that should reject junk on
physics rather than on patience - which in turn buys back lock SPEED.

For the A/B it also reimplements the PRE-2026-12-11 rule verbatim:
    association = nearest candidate within a flat STABLE_TOL = 40 px
    (Manhattan) of the track's LAST position, then the track teleports there.

Scenarios
  1 smooth ball       a ball crossing the frame at a constant ~9 px/frame
  2 zigzag patch      steps of 30 px that ALTERNATE direction.  Every single
                      step is inside the old flat 40 px tolerance, so the old
                      rule confirmed it; no ball can move like that
  3 ball AND patch    both on screen at once, which is the gym case
  4 smooth patch      a blob that drifts smoothly - shown as the case the
                      continuity gate does NOT solve (honest limitation)
  5 lock jitter       centroid noise into the old hard-set lock vs the new
                      alpha-beta lock
"""
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import driver_loader

NS = driver_loader.load_driver()
NEW = NS["update_tracks"]
GATE = NS["TRACK_GATE_PX"]
HITS_NEW = NS["STABLE_HITS"]
CONFIRM_NEW = NS["WEAK_CONFIRM_MS"]
OLD_TOL = 40.0
OLD_HITS = 5
OLD_CONFIRM = 1000

FAILS = []


def report(name, ok, detail=""):
    print("%-4s %-26s %s" % ("PASS" if ok else "FAIL", name, detail))
    if not ok:
        FAILS.append(name)


class B(object):
    """Minimal stand-in for an OpenMV blob."""
    def __init__(self, cx, cy, w=14, h=14):
        self.cx = float(cx); self.cy = float(cy)
        self.w = int(w); self.h = int(h)
        self.pixels = int(w) * int(h)
        self.roundness = 0.90
        self.rect = (int(cx - w / 2.0), int(cy - h / 2.0), int(w), int(h))


def cand(x, y, name="orange", d=1200.0):
    return (1.0, B(x, y), name, (d, True))


def old_update_tracks(tracks, cands, frame_no, hits=OLD_HITS):
    """The pre-2026-12-11 association rule, verbatim."""
    for t in tracks:
        if frame_no - t[3] > 1 + 1:
            t[2] = 0
    stable = []
    for item in cands:
        b = item[1]
        cx = float(b.cx); cy = float(b.cy)
        pick = None
        for t in tracks:
            if t[3] == frame_no:
                continue
            d = abs(t[0] - cx) + abs(t[1] - cy)
            if d <= OLD_TOL and (pick is None or d < pick[0]):
                pick = (d, t)
        if pick is None:
            t = [cx, cy, 1, frame_no]
            tracks.append(t)
        else:
            t = pick[1]
            gap = frame_no - t[3]
            t[0] = cx; t[1] = cy
            t[2] = t[2] + 1 if gap <= 2 else 1
            t[3] = frame_no
        if t[2] >= hits:
            stable.append(item)
    keep = 12 if 4 * len(cands) < 12 else 4 * len(cands)
    del tracks[:-keep]
    return stable


def first_stable(track_fn, points, hits=None):
    """Frame number at which the FIRST candidate becomes stable, or None."""
    tracks = []
    out = None
    for f, (x, y) in enumerate(points, start=1):
        if hits is None:
            st = track_fn(tracks, [cand(x, y)], f)
        else:
            st = track_fn(tracks, [cand(x, y)], f, hits)
        if st and out is None:
            out = f
    return out


print("== verify_continuity.py")
print("   driver       : %s" % os.path.relpath(driver_loader.DRIVER_PATH,
                                             driver_loader.ROOT))
print("   new gate     : TRACK_GATE_PX=%.1f px, STABLE_HITS=%d, CONFIRM=%d ms"
      % (GATE, HITS_NEW, CONFIRM_NEW))
print("   old rule     : flat %.1f px Manhattan, STABLE_HITS=%d, CONFIRM=%d ms"
      % (OLD_TOL, OLD_HITS, OLD_CONFIRM))
print()

# ---- 1 smooth ball ------------------------------------------------------
smooth = [(60.0 + 9.0 * f, 120.0 + 2.0 * f) for f in range(1, 9)]
f_new = first_stable(lambda tr, c, f: NEW(tr, c, f), smooth)
f_old5 = first_stable(lambda tr, c, f: old_update_tracks(tr, c, f, OLD_HITS), smooth)
f_old3 = first_stable(lambda tr, c, f: old_update_tracks(tr, c, f, 3), smooth)
print("1 smooth ball  ~9 px/frame")
print("     new tracker, HITS=3 -> stable at frame %s" % f_new)
print("     old tracker, HITS=5 -> stable at frame %s" % f_old5)
print("     old tracker, HITS=3 -> stable at frame %s" % f_old3)
report("smooth-ball-confirms",
       f_new is not None and f_new <= 3,
       "new confirms at frame %s (old@5 took %s)" % (f_new, f_old5))
print()

# ---- 2 zigzag patch -----------------------------------------------------
# Every step is 30 px, but the direction flips each frame.  Manhattan distance
# per step = 30 <= 40, so the OLD rule keeps the streak alive.
zig = []
x = 160.0
for f in range(1, 9):
    zig.append((x, 120.0))
    x = 160.0 + (30.0 if (f % 2) else 0.0)
zig_new = first_stable(lambda tr, c, f: NEW(tr, c, f), zig)
zig_old3 = first_stable(lambda tr, c, f: old_update_tracks(tr, c, f, 3), zig)
zig_old5 = first_stable(lambda tr, c, f: old_update_tracks(tr, c, f, OLD_HITS), zig)
print("2 zigzag patch 160 <-> 190 px, 30 px per step (old tolerance 40 px)")
print("     new tracker, HITS=3 -> stable at frame %s" % zig_new)
print("     old tracker, HITS=3 -> stable at frame %s   <-- false lock" % zig_old3)
print("     old tracker, HITS=5 -> stable at frame %s   <-- false lock" % zig_old5)
report("zigzag-rejected", zig_new is None,
       "new never confirms the zigzag (old did at frame %s)" % zig_old5)
print()

# ---- 3 ball AND zigzag patch -------------------------------------------
tracks = []
ball_first = None
for f in range(1, 10):
    bx = 60.0 + 9.0 * f
    px = 160.0 + (30.0 if (f % 2) else 0.0)
    st = NEW(tracks, [cand(bx, 120.0, "orange"), cand(px, 200.0, "white")], f)
    names = [it[2] for it in st]
    if f <= 5:
        print("     frame %d -> stable: %s" % (f, names if names else "[]"))
    if "orange" in names and ball_first is None:
        ball_first = f
report("ball-survives-clutter", ball_first is not None and ball_first <= 3,
       "orange ball stable at frame %s while the zigzag never is" % ball_first)
print()

# ---- 4 smooth patch: the honest limitation -----------------------------
drift = [(200.0 + 7.0 * f, 60.0) for f in range(1, 9)]
d_new = first_stable(lambda tr, c, f: NEW(tr, c, f), drift)
print("4 smooth patch  7 px/frame, constant direction")
print("     new tracker -> stable at frame %s" % d_new)
report("smooth-junk-NOT-solved", d_new is not None,
       "continuity alone cannot reject it (frame %s); colour/shape/bg gates must" % d_new)
print()

# ---- 5 lock jitter: hard-set vs alpha-beta -----------------------------
# Bursty wobble, not white noise: a real blob's centroid sits at a slightly
# wrong place for a RUN of frames (partial occlusion, a threshold clipping the
# limb, a neighbour merging for a moment) and then snaps back. That step is what
# an operator sees as the box "jumping"; iid noise averages away and would flatter
# the old rule.
BURST = [0.0, 3.5, -2.5, 4.5]
true_x = [100.0 + 8.0 * f for f in range(1, 25)]
noise = [BURST[(i // 3) % 4] for i in range(len(true_x))]

def steps(seq):
    return [abs(seq[i] - seq[i - 1]) for i in range(1, len(seq))]


def simulate(alpha):
    """Alpha-beta lock with the given position gain. alpha = 1.0 is the OLD
    hard set lock_cx = nx, so the sweep includes the behaviour being replaced."""
    pos = []
    cx = true_x[0]; vx = 0.0
    beta = NS["LOCK_BETA"]
    lim = NS["LOCK_VEL_MAX_PX"]
    for tx, n in zip(true_x, noise):
        pred = cx + vx
        r = (tx + n) - pred
        cx = pred + alpha * r
        vx = max(-lim, min(lim, vx + beta * r))
        pos.append(cx)
    return pos


print("5 lock overlay: alpha sweep (true motion 8.0 px/frame, BURSTY 3-frame bias)")
print("     alpha  peak-jump  mean-jitter  steady-lag")
sweep = {}
for alpha in (0.30, 0.40, 0.45, 0.55, 0.60, 0.80, 1.00):
    pos = simulate(alpha)
    s = [x - 8.0 for x in steps(pos)]          # the ball really moves 8 px/frame
    lag = sum(pos[i] - true_x[i] for i in range(len(pos))) / float(len(pos))
    sweep[alpha] = (max(s), sum(s) / float(len(s)), lag)
    print("     %.2f   %6.2f px   %6.2f px   %+6.2f px%s"
          % (alpha, max(s), sum(s) / float(len(s)), lag,
             "   <- OLD hard set" if alpha == 1.00 else ""))

chosen = NS["LOCK_ALPHA"]
old_peak = sweep[1.00][0]
new_peak = sweep[chosen][0]
old_lag = abs(sweep[1.00][2])
new_lag = abs(sweep[chosen][2])
print("     chosen LOCK_ALPHA = %.2f" % chosen)
report("lock-jitter-reduced", new_peak < old_peak * 0.7 and new_lag <= old_lag + 1.0,
       "peak jump %.2f -> %.2f px, steady lag %.2f -> %.2f px" % (old_peak, new_peak, old_lag, new_lag))
print()

# ---- 5b one dropped frame must NOT cost stability ----------------------
blip = [(60.0 + 9.0 * f, 120.0) for f in range(1, 9)]
tracks = []
got = None
for f in range(1, 9):
    if f == 3:
        continue                     # the ball is briefly not detected
    x, y = blip[f - 1]
    st = NEW(tracks, [cand(x, y)], f)
    if st and got is None:
        got = f
report("one-drop-still-confirms", got is not None and got <= 4,
       "ball with frame 3 missing confirms at frame %s" % got)
print()

# ---- 6 lock speed -------------------------------------------------------
old_total = OLD_HITS * 100 + OLD_CONFIRM      # 5 frames @100 ms + 1000 ms
new_total = HITS_NEW * 100 + CONFIRM_NEW
print("6 worst-case time to lock (at ~10 fps, one frame = 100 ms)")
print("     old: %d frames + %d ms = %d ms" % (OLD_HITS, OLD_CONFIRM, old_total))
print("     new: %d frames + %d ms = %d ms" % (HITS_NEW, CONFIRM_NEW, new_total))
report("lock-faster", new_total < old_total,
       "%.0f%% faster (%d ms -> %d ms)" % (100.0 * (1.0 - new_total / float(old_total)),
                                           old_total, new_total))
print()

if FAILS:
    print("FAILED: %s" % ", ".join(FAILS))
    sys.exit(1)
print("ALL CHECKS PASSED (6)")
