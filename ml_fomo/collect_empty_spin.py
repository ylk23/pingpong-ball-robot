#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""collect_empty_spin.py -- Automated 5-round 360-deg empty-venue capture on OpenMV.

Workflow (runs in OpenMV RAM over raw REPL COM7; never writes to /flash):
  - Repeats `rounds` times (default 5):
      1. Starts slow continuous in-place spin (speed +/-150, ~13.5 s per 360 deg;
         alternates CCW on odd rounds and CW on even rounds so the USB cable
         never twists more than 1 turn).
      2. OpenMV GREEN LED flashes on every captured QVGA JPEG (~20 frames/round,
         saved immediately to 05_数据与日志/dataset_balls/images/).
      3. Sends 62 B neutral stop frame x3 immediately after 1 full revolution.
      4. OpenMV RED LED flashes for 5.0 s while car stays stopped so the user
         can move the car to the next venue position.
  - Hard try/finally always sends 62 B neutral stop x3 on normal exit or Ctrl-C.

SAFETY:
  - Keep ONLY OpenMV USB connected to PC (STM32 USB MUST stay unplugged).
  - STM32 <-> OpenMV 5V wire MUST remain disconnected (GND + TX + RX only).
"""

from __future__ import annotations

import argparse
import base64
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, os.pardir, os.pardir))
sys.path.insert(0, os.path.join(ROOT, "01_代码", "联调_20261206"))
from openmv_repl import OpenMVRepl  # noqa: E402

DEFAULT_OUT = os.path.join(ROOT, "05_数据与日志", "dataset_balls", "images")

# Calibrated slow spin (+/-150, ~27 deg/s -> ~13.5 s per full 360 deg)
# Wheel polarity: LF=007(+), RF=009(+), LR=006(+), RR=008(-)
CMD_SPIN_CCW = "{#007P1350T0000!#009P1650T0000!#006P1350T0000!#008P1350T0000!}"
CMD_SPIN_CW  = "{#007P1650T0000!#009P1350T0000!#006P1650T0000!#008P1650T0000!}"
CMD_STOP     = "{#007P1500T0000!#009P1500T0000!#006P1500T0000!#008P1500T0000!}"

BOARD_INIT_CODE = f"""
import csi, pyb, time, ubinascii, gc

_uart = pyb.UART(3, 115200)
_lr = pyb.LED(1)
_lg = pyb.LED(2)
_lb = pyb.LED(3)

def _leds_off():
    _lr.off(); _lg.off(); _lb.off()

def _stop_car():
    for _ in range(3):
        _uart.write('{CMD_STOP}')
        time.sleep_ms(50)

def _send_spin(cmd):
    _uart.write(cmd)
    time.sleep_ms(20)
    _uart.write(cmd)

def _blink_red(sec):
    _leds_off()
    _stop_car()
    n = int(sec * 2)
    for _ in range(n):
        _lr.on()
        time.sleep_ms(250)
        _lr.off()
        time.sleep_ms(250)

_leds_off()
_stop_car()
_cam = csi.CSI()
_cam.reset()
_cam.pixformat(csi.RGB565)
_cam.framesize(csi.QVGA)
for _ in range(15):
    _cam.snapshot()
    time.sleep_ms(50)
print('INIT_OK')
"""

SNAP_CODE = """
_lg.on()
_img = _cam.snapshot()
_jb = _img.to_jpeg(quality=85).bytearray()
_lg.off()
_b64 = ubinascii.b2a_base64(_jb).decode('ascii').replace('\\n', '')
print('JPG_BEGIN', len(_jb))
for _i in range(0, len(_b64), 1024):
    print('J ' + _b64[_i:_i+1024])
print('JPG_END')
del _img, _jb, _b64
gc.collect()
"""


def parse_jpeg(out_text: str):
    claimed = None
    chunks = []
    done = False
    for ln in out_text.splitlines():
        s = ln.strip()
        if s.startswith("JPG_BEGIN "):
            try:
                claimed = int(s.split()[1])
            except Exception:
                claimed = None
        elif s.startswith("J "):
            chunks.append(s[2:])
        elif s == "JPG_END":
            done = True
    if not done or not chunks:
        return None
    try:
        raw = base64.b64decode("".join(chunks))
    except Exception:
        return None
    if claimed is not None and len(raw) != claimed:
        return None
    return raw


def save_contact_sheet(paths, out_path):
    if not paths:
        return
    idxs = np.linspace(0, len(paths) - 1, min(20, len(paths)), dtype=int)
    thumbs = []
    for i in idxs:
        p = paths[int(i)]
        bgr = cv2.imdecode(np.fromfile(p, dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            continue
        t = cv2.resize(bgr, (240, 180), interpolation=cv2.INTER_AREA)
        cv2.putText(t, os.path.basename(p).replace("venue_empty_omv_", ""), (4, 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        thumbs.append(t)
    if not thumbs:
        return
    cols = 4
    while len(thumbs) % cols != 0:
        thumbs.append(np.zeros_like(thumbs[0]))
    rows = [np.hstack(thumbs[r:r + cols]) for r in range(0, len(thumbs), cols)]
    sheet = np.vstack(rows)
    ok, buf = cv2.imencode(".jpg", sheet, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
    if ok:
        buf.tofile(out_path)


def main():
    ap = argparse.ArgumentParser(description="5-round slow continuous spin empty-venue capture")
    ap.add_argument("--port", default="COM7")
    ap.add_argument("--out", default=DEFAULT_OUT)
    ap.add_argument("--rounds", type=int, default=5)
    ap.add_argument("--spin-sec", type=float, default=13.5, help="Duration of 1 full 360-deg spin at +/-150")
    ap.add_argument("--pause-sec", type=float, default=5.0, help="Red-blink reposition pause between rounds")
    ap.add_argument("--prep-sec", type=float, default=3.0, help="Initial red-blink countdown before round 1")
    ap.add_argument("--min-gap", type=float, default=0.65, help="Minimum seconds between frames (~20 frames/round)")
    ap.add_argument("--prefix", default="venue_empty_omv")
    ap.add_argument("--contact", default="", help="Optional path to save contact sheet jpg")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    saved_paths = []
    seq = 0

    print(f"Connecting OpenMV on {args.port}...")
    with OpenMVRepl(port=args.port) as r:
        r.exec("print('READY')")
        out, err = r.exec(BOARD_INIT_CODE, timeout=20.0)
        if "INIT_OK" not in out or err.strip():
            raise RuntimeError(f"Board init failed: out={out!r} err={err!r}")
        print("OpenMV camera + UART3 initialized (car stopped).")

        try:
            if args.prep_sec > 0:
                print(f"Preparing: RED blink for {args.prep_sec:.1f}s before Round 1...", flush=True)
                r.exec(f"_blink_red({args.prep_sec:.1f})", timeout=args.prep_sec + 5.0)

            for rd in range(1, args.rounds + 1):
                # Alternate CCW / CW so the USB cable never twists > 1 revolution
                cmd = CMD_SPIN_CCW if (rd % 2 == 1) else CMD_SPIN_CW
                direction = "CCW(left)" if (rd % 2 == 1) else "CW(right)"
                print(f"\n=== Round {rd}/{args.rounds}: GREEN blink + continuous slow spin {direction} ({args.spin_sec:.1f}s) ===", flush=True)

                r.exec(f"_leds_off(); _send_spin('{cmd}')", timeout=5.0)
                t_start = time.time()
                rd_count = 0
                try:
                    while True:
                        elapsed = time.time() - t_start
                        if elapsed >= args.spin_sec:
                            break
                        t_frame = time.time()
                        sout, serr = r.exec(SNAP_CODE, timeout=10.0)
                        if serr.strip():
                            print(f"  WARN snap stderr: {serr.strip()[:120]}", flush=True)
                            continue
                        jpg = parse_jpeg(sout)
                        if jpg is None:
                            print("  WARN malformed jpeg skipped", flush=True)
                            continue
                        seq += 1
                        rd_count += 1
                        fn = f"{args.prefix}_{seq:03d}_r{rd}.jpg"
                        fp = os.path.join(args.out, fn)
                        with open(fp, "wb") as f:
                            f.write(jpg)
                        saved_paths.append(fp)
                        print(f"  [R{rd} #{rd_count:02d} t={time.time()-t_start:4.1f}s] saved {fn} ({len(jpg)} B)", flush=True)

                        # Keep minimum spacing so frames cover the full 360 deg evenly
                        dt_f = time.time() - t_frame
                        rem = args.spin_sec - (time.time() - t_start)
                        sleep_t = min(max(0.0, args.min_gap - dt_f), max(0.0, rem))
                        if sleep_t > 0.02:
                            time.sleep(sleep_t)
                finally:
                    # Safety critical: always stop wheels immediately after each round
                    r.exec("_leds_off(); _stop_car(); print('STOP_OK')", timeout=5.0)

                print(f"=== Round {rd}/{args.rounds} DONE: {rd_count} frames captured. Car STOPPED. ===", flush=True)
                if rd < args.rounds:
                    print(f">>> RED BLINK {args.pause_sec:.0f}s: MOVE CAR TO POSITION {rd + 1}/{args.rounds} NOW! <<<", flush=True)
                    r.exec(f"_blink_red({args.pause_sec:.1f})", timeout=args.pause_sec + 5.0)
                else:
                    print(f">>> Final RED BLINK {args.pause_sec:.0f}s: ALL {args.rounds} ROUNDS COMPLETE! <<<", flush=True)
                    r.exec(f"_blink_red({args.pause_sec:.1f})", timeout=args.pause_sec + 5.0)
        finally:
            try:
                r.exec("_leds_off(); _stop_car()", timeout=5.0)
            except Exception:
                pass

    if args.contact and saved_paths:
        save_contact_sheet(saved_paths, args.contact)
        print(f"Saved contact sheet -> {args.contact}")
    print(f"\nCAPTURE_COMPLETE total={len(saved_paths)} dir={args.out}")


if __name__ == "__main__":
    main()
