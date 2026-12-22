"""verify_firmware_blob_shape.py - adversarial-blob regression for the
2026-12-06 field crash (TypeError: can't convert tuple to int).

WHAT WENT WRONG ON THE BOARD
    On the real camera a blob field came back NON-SCALAR in a dark scene.
    iter_gated_blobs() did int(val(b, "w", 0)) on it and raised, weak_run() had
    no guard, the app died on frame 1..3 and the car never received a command.

WHAT THIS FILE PROVES, OFFLINE
    A. pc/omv_emu.py now models the firmware blob OBJECT (type() named tuple
       while isinstance(b, tuple) is False, len() == 23, int attributes,
       b.w() raising TypeError) and the firmware THRESHOLD validation (a flat
       6-tuple is rejected).
    B. iter_gated_blobs() survives hostile blobs (w/h as tuples, missing
       w/h, rect as a tuple, w as a string) and weak_run() survives both
       those and a scan that throws: no exception escapes, no motion command
       is ever sent (only the stop command), and the FIELD_ODD / SCAN_ERR counters and
       their log lines appear.

Run:  python -B verify_firmware_blob_shape.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import omv_emu, driver_loader  # noqa: E402

FAILS = []
MOTION = ("$QJ!", "$HT!", "$ZZ!", "$YZ!", "$ZPY!", "$YPY!", "$WAJ!", "$DJR!")
TRANSLATION = ("$QJ!", "$HT!", "$ZPY!", "$YPY!", "$WAJ!", "$DJR!")
BALL_FRAME = os.path.join(omv_emu.ROOT, "openmv_ball_full_20261206.jpg")


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + (("  " + str(detail)) if detail else ""))
    if not cond:
        FAILS.append(name)


class Hostile(object):
    # A blob whose fields are whatever the test wants them to be. Attributes
    # that are not set raise AttributeError, exactly like a missing firmware
    # field, so val() has to fall back to its caller default.
    def __init__(self, **kw):
        for k, v in kw.items():
            object.__setattr__(self, k, v)


BASE = dict(x=170, y=126, cx=175.0, cy=130.0, w=9, h=8, pixels=40,
            roundness=0.8, rotation=0.0, code=1, count=1, perimeter=20,
            rect=(170, 126, 9, 8), corners=(), density=0.55)


def hostile(**over):
    kw = dict(BASE)
    for k, v in over.items():
        if v is None:
            kw.pop(k, None)
        else:
            kw[k] = v
    return Hostile(**kw)


class ExplodingList(list):
    # find_blobs() itself succeeds, but walking its result throws. That escapes
    # iter_gated_blobs() (whose per-mask try only wraps the find_blobs call) and
    # is the class of failure weak_run() guards: the frame is skipped, the lock
    # is dropped and STOP_CMD holds the car.
    def __iter__(self):
        raise TypeError("can't convert tuple to int")


def drive(ns, frames, patch):
    """Run weak_run() over `frames` with find_blobs patched. Returns
    (commands, printed lines, uart)."""
    clock = ns.get("_pc_clock") or driver_loader.FakeTime()
    cam = omv_emu.CSI(frames, sim_fps_ms=160.0)
    cam.clock = clock
    uart = driver_loader.FakeUART(clock)
    leds = driver_loader.make_leds()
    lines = []
    ns["print"] = lambda *a: lines.append(" ".join(str(x) for x in a))
    real = omv_emu.EmuImage.find_blobs
    omv_emu.EmuImage.find_blobs = patch
    try:
        ns["weak_run"](cam, uart, leds)
    except omv_emu.Done:
        pass
    except Exception as exc:  # a crash here is the failure this file exists for
        lines.append("ESCAPED %s: %s" % (type(exc).__name__, exc))
    finally:
        omv_emu.EmuImage.find_blobs = real
    return [c for _, c in uart.log], lines, uart


def main():
    ns = driver_loader.load_driver(driver_loader.DRIVER_PATH)
    img = omv_emu.load_frame(BALL_FRAME)[0]
    mask = list(ns["WHITE_DARK_MASKS"]) or [[(17, 55, -14, 14, -14, 14)]]
    ns["adapted_colours"](ns["frame_median"](img))
    mask = ns["WHITE_DARK_MASKS"]
    blobs = img.find_blobs(mask[0], pixels_threshold=8, merge=False)
    b = sorted(blobs, key=lambda z: -z.pixels)[0]

    # ---- A. the emulator models the firmware blob object -----------------
    print("== A. firmware blob shape")
    check("type(b) is the class named tuple", type(b).__name__ == "tuple", type(b))
    check("isinstance(b, tuple) is False", isinstance(b, tuple) is False)
    check("len(b) == 23", len(b) == 23, len(b))
    check("positional fields are scalars",
          all(isinstance(v, (int, float, tuple)) for v in list(b)[:8]),
          [type(v).__name__ for v in list(b)[:8]])
    check("w is an int attribute, not callable", isinstance(b.w, int) and not callable(b.w))
    try:
        b.w()
        check("b.w() raises TypeError", False, "no exception")
    except TypeError as exc:
        check("b.w() raises TypeError", True, exc)
    flat = (33, 56, -14, 14, -14, 14)
    for label, arg, want_ok in (("flat 6-tuple rejected", flat, False),
                                ("single wrapped row accepted", ((33, 56, -14, 14, -14, 14),), True),
                                ("multi-row tuple accepted",
                                 ((33, 56, -14, 14, -14, 14), (0, 60, -20, 20, -20, 20)), True),
                                ("list of rows accepted",
                                 [[33, 56, -14, 14, -14, 14]], True)):
        try:
            img.find_blobs(arg, pixels_threshold=40, merge=False)
            ok = want_ok
            detail = "no exception"
        except TypeError as exc:
            ok = not want_ok
            detail = exc
        check(label, ok, detail)

    # ---- B1. hostile fields must not escape iter_gated_blobs() -------------
    print("== B1. iter_gated_blobs() with hostile blobs")
    # wants_candidate False = the field really is unusable, so no blob may
    # reach the selection stage. The two exceptions are deliberate and are
    # argued here rather than silently dropped:
    #   * w = "7": float("7") succeeds, so val() legitimately returns the
    #     string and int() coerces it - the driver neither crashes nor logs
    #     FIELD_ODD, and a blob with a plausible geometry IS a candidate. That
    #     is correct behaviour, not a hole.
    #   * rect = (1, 2, 3, 4): rect is the ONE field read with default=None
    #     (drawing only, never a gate), so keeping the tuple is intended.
    cases = (("w is a tuple", {"w": (1, 2)}, False, True),
             ("h is a tuple", {"h": (3, 4)}, False, True),
             ("w is a string", {"w": "7"}, True, False),
             ("w missing", {"w": None}, False, False),
             ("h missing", {"h": None}, False, False),
             ("rect is a tuple", {"rect": (1, 2, 3, 4)}, True, False))
    for label, over, wants_candidate, wants_field_odd in cases:
        bad = hostile(**over)
        ns["FIELD_ODD"][0] = 0          # reset the cell so the <=4 log line fires
        printed = []
        real_print = ns.get("print")
        ns["print"] = lambda *a: printed.append(" ".join(str(x) for x in a))
        img.find_blobs = lambda *a, **k: [bad]
        err = None
        try:
            got = list(ns["iter_gated_blobs"](img, ns["adapted_colours"](48.0)))
        except Exception as exc:
            err = "%s: %s" % (type(exc).__name__, exc)
        finally:
            del img.find_blobs
            if real_print is None:
                del ns["print"]
            else:
                ns["print"] = real_print
        check("no exception: " + label, err is None, err or "clean")
        check(("candidate allowed by design: " if wants_candidate
               else "no candidate: ") + label,
              len(got) >= 1 if wants_candidate else len(got) == 0, len(got))
        if wants_field_odd:
            check("FIELD_ODD counted and logged: " + label,
                  ns["FIELD_ODD"][0] >= 1 and any("FIELD_ODD" in l for l in printed),
                  (ns["FIELD_ODD"][0], printed[-1:] or ""))
        else:
            check("no FIELD_ODD expected: " + label, ns["FIELD_ODD"][0] == 0,
                  ns["FIELD_ODD"][0])

    # ---- B2. weak_run() must survive both failure modes -------------------
    print("== B2. weak_run() end to end")
    frames = [omv_emu.load_frame(BALL_FRAME)[0] for _ in range(8)]
    cmds, lines, _uart = drive(ns, frames,
                               lambda *a, **k: ExplodingList())
    check("scan that throws: no ESCAPED line",
          not any(l.startswith("ESCAPED") for l in lines),
          [l for l in lines if l.startswith("ESCAPED")][:1])
    check("scan that throws: SCAN_ERR counted", ns["SCAN_ERR"][0] >= 1, ns["SCAN_ERR"][0])
    check("scan that throws: SCAN_ERR logged", any(l.startswith("SCAN_ERR") for l in lines),
          [l for l in lines if l.startswith("SCAN_ERR")][:1])
    stop_wire = ns["wire_cmd"](ns["STOP_CMD"]) if "wire_cmd" in ns else ns["STOP_CMD"]
    telemetry = {"$POSE?!", "$POSEZ!", "$ENC?!", "$ENCZ!", "$IMU?!"}
    check("scan that throws: no motion command",
          all(c not in MOTION for c in cmds) and all(c == stop_wire or c in telemetry for c in cmds),
          sorted(set(cmds)))
    # Only the genuinely unusable fields here: a lock needs 5 stable frames, and
    # 8 are served, so if any of these could be gated the car would move.
    bad_list = [hostile(w=(1, 2)), hostile(h=(3, 4)), hostile(w=None)]
    ns["FIELD_ODD"][0] = 0
    before = ns["FIELD_ODD"][0]
    cmds2, lines2, _u2 = drive(ns, frames, lambda *a, **k: list(bad_list))
    check("hostile blobs: no ESCAPED line",
          not any(l.startswith("ESCAPED") for l in lines2),
          [l for l in lines2 if l.startswith("ESCAPED")][:1])
    check("hostile blobs: FIELD_ODD counted", ns["FIELD_ODD"][0] > before,
          (before, ns["FIELD_ODD"][0]))
    check("hostile blobs: FIELD_ODD logged", any(l.startswith("FIELD_ODD") for l in lines2),
          [l for l in lines2 if l.startswith("FIELD_ODD")][:1])
    # 2026-12-14: with no lockable ball the driver now SEARCHES by duty-cycled
    # in-place turning, so the search spin ($ZZ!, SEARCH_CMD) is expected here.
    # The property that still must hold is that junk never drives the car
    # anywhere: no translation command, and nothing but stop/search.
    search_wire = ns["wire_cmd"](ns["SEARCH_CMD"]) if "wire_cmd" in ns else ns["SEARCH_CMD"]
    fwd_wire = ns["wire_cmd"]("$QJ!") if "wire_cmd" in ns else "$QJ!"
    back_wire = ns["wire_cmd"]("$HT!") if "wire_cmd" in ns else "$HT!"
    bad_wires = set(TRANSLATION) | {fwd_wire, back_wire}
    check("hostile blobs: no translation, only stop + search spin",
          all(c not in bad_wires for c in cmds2)
          and all(c == stop_wire or c == search_wire or c in telemetry for c in cmds2),
          sorted(set(cmds2)))

    print("")
    if FAILS:
        print("FAILED  %d of %d checks failed: %s" % (len(FAILS), 20, "; ".join(FAILS[:6])))
        return 1
    print("ALL CHECKS PASSED  hostile-blob regression clean")
    return 0


if __name__ == "__main__":
    sys.exit(main())