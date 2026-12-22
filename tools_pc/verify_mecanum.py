"""verify_mecanum.py - offline checks for the four-mecanum-wheel kinematics.

Runs the geometry the operator measured on 2026-12-11 through the kinematics
module and cross-checks it against things already known to be true:
  * the six firmware actions (ground truth: the operator watched all six move)
  * the bus frames the board actually mirrored during the direction scan
  * the classmate straight-line calibration table

Run:  python -B verify_mecanum.py
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import mecanum as m

FAILS = []


def check(name, ok, detail=""):
    print(("  PASS  " if ok else "  FAIL  ") + name + (("   " + detail) if detail else ""))
    if not ok:
        FAILS.append(name)


def near(a, b, tol):
    return abs(a - b) <= tol


print("verify_mecanum.py")
print()
print("[1] geometry from the tape measure")
check("track centre-to-centre = 386 - 36 = 350", near(m.TRACK_CC_MM, 350.0, 1e-9),
      "%.1f mm" % m.TRACK_CC_MM)
check("wheel radius 40 mm", near(m.R_MM, 40.0, 1e-9), "%.1f mm" % m.R_MM)
check("lx = 85 mm, ly = 175 mm", near(m.LX_MM, 85.0, 1e-9) and near(m.LY_MM, 175.0, 1e-9),
      "lx=%.1f ly=%.1f" % (m.LX_MM, m.LY_MM))
check("rotation arm L = lx + ly = 260 mm", near(m.L_MM, 260.0, 1e-9), "%.1f mm" % m.L_MM)
check("L differs from the traced radius (%.1f mm)" % m.WHEEL_TRACE_R_MM,
      not near(m.L_MM, m.WHEEL_TRACE_R_MM, 1.0))
check("car is much wider than it is long", m.LY_MM > m.LX_MM,
      "track/wheelbase = %.2f" % (m.TRACK_CC_MM / m.WHEELBASE_MM))
check("camera sits 35 mm BEHIND the rotation centre", near(m.CAMERA_FROM_CENTRE_MM, 35.0, 1e-9),
      "%.1f mm" % m.CAMERA_FROM_CENTRE_MM)


def pure(speeds, want_x=0.0, want_y=0.0, want_w=0.0, label=""):
    vx, vy, wz = m.forward(*speeds)
    ok = near(vx, want_x, 1e-6) and near(vy, want_y, 1e-6) and near(wz, want_w, 1e-6)
    check(label, ok, "-> vx=%.1f vy=%.1f wz=%.4f" % (vx, vy, wz))


print()
print("[2-7] the six firmware actions must decompose into the motion they produce")
print("      (car_run argument order is lf, rf, lr, rr - z_main.c:743)")
V = 150.0
pure((V, V, V, V), want_x=V, label="$QJ! forward      -> pure +x")
pure((-V, V, -V, V), want_w=V / m.L_MM, label="$ZZ! turn left    -> pure +wz")
pure((V, -V, V, -V), want_w=-V / m.L_MM, label="$YZ! turn right   -> pure -wz")
pure((-V, V, V, -V), want_y=V, label="$ZPY! strafe left -> pure +y")
pure((V, -V, -V, V), want_y=-V, label="$YPY! strafe right-> pure -y")
pure((-V, -V, -V, -V), want_x=-V, label="$HT! reverse      -> pure -x")

print()
print("[8] inverse() must undo forward() for arbitrary twists")
random.seed(20261211)
worst = 0.0
for _ in range(2000):
    vx = random.uniform(-400, 400)
    vy = random.uniform(-400, 400)
    wz = random.uniform(-2.0, 2.0)
    w = m.inverse(vx, vy, wz)
    b = m.forward(*w)
    worst = max(worst, abs(b[0] - vx), abs(b[1] - vy), abs(b[2] - wz) * m.L_MM)
check("2000 random twists round-trip", worst < 1e-9, "worst residual %.2e mm/s" % worst)

zz = (-V, V, -V, V)                       # the $ZZ! argument vector

print()
print("[9] the calibration table predicts a LARGE drift whenever the car turns")
print("    Premise of car_forward_calibration.h: command = ratio * 150 buys the")
print("    SAME ground speed on every wheel. Under that premise, sending the SAME")
print("    command to every wheel - which is exactly what $ZZ! does, because")
print("    car_run() compensates only when all four inputs are equal AND positive")
print("    (z_main.c:759) - MUST give unequal ground speeds, hence translation.")
raw = dict(zip(m.WHEEL_ORDER, zz))
gnd = dict((w, raw[w] / m.CAL_RATIO[w] / V) for w in m.WHEEL_ORDER)
mean_abs = sum(abs(gnd[w]) for w in m.WHEEL_ORDER) / 4.0
gvx, gvy, gwz = m.forward(*[gnd[w] for w in m.WHEEL_ORDER])
drift = abs(gvx) / mean_abs
print("       wheel ground speeds, in units of the $QJ! forward speed: %s"
      % ", ".join("%s=%+.3f" % (w, gnd[w]) for w in m.WHEEL_ORDER))
print("       -> vx=%+.3f  vy=%+.3f  wz=%.5f rad per unit of time" % (gvx, gvy, gwz))
check("left turn drifts BACKWARD by >15% of the wheel speed", gvx < 0 and drift > 0.15,
      "%.1f%% of the mean wheel speed" % (drift * 100.0))
check("sideways component of that turn stays small", abs(gvy) / mean_abs < 0.02,
      "%.2f%%" % (abs(gvy) / mean_abs * 100.0))
ideal_wz = 1.0 / m.L_MM                    # every wheel at the $QJ! speed
check("turn rate at command 150 exceeds a compensated turn", gwz / ideal_wz > 1.10,
      "%.1f%% of the ideal %.5f rad/unit" % (gwz / ideal_wz * 100.0, ideal_wz))

print()
print("    Same result in the form that matters operationally, at the SAME")
print("    command magnitude 150 for both actions:")
t_turn = math.radians(90.0) / gwz
slide = abs(gvx) * t_turn
print("       $QJ! forward speed ................ 1.000 unit")
print("       $ZZ! turn rate .................... %.5f rad/unit" % gwz)
print("       a 90 deg turn takes ............... %.1f units of time" % t_turn)
print("       in which $QJ! would have driven ... %.1f units forward" % t_turn)
print("       while the car slides BACKWARD ..... %.1f units" % slide)
check("a 90 deg turn carries a real backward slide", slide > 0.15,
      "%.1f%% of the forward-equivalent distance" % (slide / t_turn * 100.0))

print()
print("[10] the raw-frame channel can supply the compensation $ZZ! never gets")
fix = m.calibrated_twist(0.0, 0.0, V / m.L_MM)
print("       calibrated left turn logical: %s"
      % ", ".join("%s=%+d" % (w, fix[w]) for w in m.WHEEL_ORDER))
print("       -> frame %s" % m.frame_for(fix))
check("calibrated turn reproduces the LF=99 RF=150 LR=100 RR=150 ratio",
      [abs(fix[w]) for w in m.WHEEL_ORDER] == [99, 150, 100, 150],
      str([fix[w] for w in m.WHEEL_ORDER]))
check("calibrated turn frame is NOT what $ZZ! sends",
      m.frame_for(fix) != m.frame_for(raw))
gfix = [fix[w] / m.CAL_RATIO[w] for w in m.WHEEL_ORDER]
f2 = m.forward(*gfix)
check("and it removes the drift entirely", abs(f2[0]) < 1e-9 and abs(f2[1]) < 1e-9,
      "vx=%.1e vy=%.1e (was %.3f backward)" % (f2[0], f2[1], gvx))

print()
print("[11] frame_for() must reproduce the frames the board ACTUALLY mirrored")
OBS_QJ = "{#007P1599T0000!#009P1650T0000!#006P1600T0000!#008P1350T0000!}"
OBS_ZZ = "{#007P1350T0000!#009P1650T0000!#006P1350T0000!#008P1350T0000!}"
got_qj = m.frame_for(dict(m.CAL_AT_REF))
got_zz = m.frame_for(raw)
check("$QJ! matches the observed mirror (calibration applied)", got_qj == OBS_QJ, got_qj)
check("$ZZ! matches the observed mirror (NO calibration)", got_zz == OBS_ZZ, got_zz)
check("008 is the one channel whose polarity is inverted",
      m.frame_for({"LF": 0, "RF": 0, "LR": 0, "RR": 150}).find("#008P1350") > 0,
      "RR=+150 -> P1350")

print()
print("[12] speed-independent turn/forward equivalence")
check("90 deg costs the same wheel travel as 408.4 mm of driving",
      near(m.forward_equivalent_mm(90.0), 260.0 * math.pi / 2.0, 0.05),
      "%.1f mm" % m.forward_equivalent_mm(90.0))
check("360 deg costs %.0f mm" % m.forward_equivalent_mm(360.0),
      near(m.forward_equivalent_mm(360.0), 2.0 * math.pi * 260.0, 0.05))
for v in (50.0, 100.0, 200.0):
    t = m.turn_seconds(90.0, v)
    check("  a wheel at %.0f mm/s -> 90 deg in %.2f s" % (v, t),
          near(t, (math.pi / 2.0) * m.L_MM / v, 1e-6))

print()
print("[13] which of the six actions does the calibration premise actually spoil?")
print("     ground speed = command / ratio, normalised so 1.0 is the speed $QJ!")
print("     drives at. $QJ! is the one command car_run() DOES compensate, so its")
print("     command vector is the calibration vector itself, not +-150.")
ACTIONS = [
    ("$QJ! fwd", None, "x"),
    ("$HT! rev", (-V, -V, -V, -V), "x"),
    ("$ZZ! left", (-V, V, -V, V), "w"),
    ("$YZ! right", (V, -V, V, -V), "w"),
    ("$ZPY! left", (-V, V, V, -V), "y"),
    ("$YPY! right", (V, -V, -V, V), "y"),
]
print()
print("     %-13s %9s %9s %9s   %s" % ("action", "vx", "vy", "L*wz", "unintended"))
bad = []
good = []
for name, args, axis in ACTIONS:
    cmd = dict(m.CAL_AT_REF) if args is None else dict(zip(m.WHEEL_ORDER, args))
    gg = dict((w, cmd[w] / m.CAL_RATIO[w] / V) for w in m.WHEEL_ORDER)
    vx, vy, wz = m.forward(*[gg[w] for w in m.WHEEL_ORDER])
    comp = {"x": vx, "y": vy, "w": m.L_MM * wz}
    intended = abs(comp[axis])
    unintended = sum(abs(comp[k]) for k in comp if k != axis)
    frac = (unintended / intended) if intended else float("inf")
    print("     %-13s %+9.4f %+9.4f %+9.4f   %5.1f%%"
          % (name, vx, vy, m.L_MM * wz, frac * 100.0))
    (good if frac < 0.02 else bad).append((name, frac))
print()
check("forward plus both strafes come out clean (<2%)", len(good) == 3,
      ", ".join("%s %.1f%%" % (n, f * 100.0) for n, f in good))
check("reverse plus both turns are contaminated (>15%)", len(bad) == 3,
      ", ".join("%s %.1f%%" % (n, f * 100.0) for n, f in bad))
check("the contamination is symmetric: all three sit at the same value",
      len(bad) == 3 and max(f for _, f in bad) - min(f for _, f in bad) < 1e-9,
      "%.2f%% each" % (bad[0][1] * 100.0) if bad else "n/a")
check("check 13 agrees with check 9 on the size of the $ZZ! drift",
      len(bad) == 3 and near(bad[0][1], (abs(gvx) + abs(gvy)) / (m.L_MM * gwz), 1e-9),
      "%.5f vs %.5f" % (bad[0][1] if bad else -1.0,
                        (abs(gvx) + abs(gvy)) / (m.L_MM * gwz)))

print()
if FAILS:
    print("FAILED %d check(s): %s" % (len(FAILS), "; ".join(FAILS)))
    sys.exit(1)
print("ALL CHECKS PASSED")