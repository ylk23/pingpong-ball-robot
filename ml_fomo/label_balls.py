#!/usr/bin/env python3
"""label_balls.py -- Centroid-click annotation & manual-correction tool for FOMO.

FOMO only requires the CENTER (cx, cy) of each ball -- 1 click per ball!

Controls (in OpenCV window):
  Left-click (empty)       : add WHITE ball centroid (cyan circle)
  Right-click (empty)      : add ORANGE ball centroid (orange circle)
  Left-drag on a point     : MOVE / fine-tune that point's position
  Middle-click / R / Backspace / Delete on hovered point : DELETE that specific point
  T on hovered point       : TOGGLE class (white <-> orange) for that point
  Z                        : undo last added point
  C                        : clear all points on current image
  P                        : run auto-prelabel on current image only
  SPACE / Enter            : CONFIRM (mark VERIFIED) & go to NEXT image
  A / Left-Arrow           : go to PREVIOUS image (browse/edit without forcing verified)
  D / Right-Arrow          : go to NEXT image (browse/edit without forcing verified)
  U                        : jump to next UNVERIFIED image
  V                        : UN-VERIFY current image (clear verified flag)
  X                        : toggle SKIP/DROP bad/blurry image (excluded from training)
  Q / ESC                  : save labels.json and quit

Usage:
  python -B label_balls.py
  python -B label_balls.py --unlabeled-only
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, os.pardir, os.pardir))
DEFAULT_DATASET = os.path.join(ROOT, "05_数据与日志", "dataset_balls")

try:
    sys.path.insert(0, HERE)
    from prelabel_balls import detect_orange, detect_white
except Exception:
    detect_orange = None
    detect_white = None

SCALE = 3       # Display 320x240 at 960x720
HDR_H = 54      # Top two-line status/help bar height
HIT_R = 16      # Display pixels for hover / drag / delete hit-testing


def imread_u(path: str):
    data = np.fromfile(path, dtype=np.uint8)
    return cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None


def load_labels(path: str) -> dict:
    if os.path.isfile(path):
        with open(path, "r", encoding="utf-8-sig") as f:
            return json.load(f)
    return {"classes": ["white", "orange"], "images": {}}


def save_labels(path: str, data: dict):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    os.replace(tmp, path)


def main():
    ap = argparse.ArgumentParser(description="Centroid-click labeler & manual corrector for FOMO")
    ap.add_argument("--dataset", default=DEFAULT_DATASET)
    ap.add_argument("--unlabeled-only", action="store_true")
    args = ap.parse_args()

    img_dir = os.path.join(args.dataset, "images")
    if not os.path.isdir(img_dir):
        print(f"ERROR: image folder not found: {img_dir}")
        sys.exit(1)

    lbl_path = os.path.join(args.dataset, "labels.json")
    data = load_labels(lbl_path)
    images_map = data.setdefault("images", {})

    files = sorted(f for f in os.listdir(img_dir) if f.lower().endswith((".jpg", ".jpeg", ".png", ".bmp")))
    if not files:
        print(f"No images found in {img_dir}")
        sys.exit(1)

    idx = 0
    if args.unlabeled_only:
        for i, fn in enumerate(files):
            ent = images_map.get(fn)
            if not ent or (not ent.get("verified", False) and not ent.get("skipped", False)):
                idx = i
                break

    state = {
        "pts": [],         # list of {"cls": "white"|"orange", "x": float, "y": float}
        "dirty": False,
        "skipped": False,
        "mouse_xy": (-1, -1),
        "hover_i": -1,
        "drag_i": -1,
        "bgr": None,
        "msg": "",
    }

    def find_nearest_pt(dx: int, dy: int) -> int:
        best_i = -1
        best_d = HIT_R + 1.0
        for i, p in enumerate(state["pts"]):
            px = p["x"] * SCALE
            py = HDR_H + p["y"] * SCALE
            d = math.hypot(dx - px, dy - py)
            if d < best_d:
                best_d = d
                best_i = i
        return best_i

    def load_cur():
        fn = files[idx]
        entry = images_map.get(fn)
        state["pts"] = [dict(p) for p in entry.get("balls", [])] if entry else []
        state["skipped"] = bool(entry.get("skipped", False)) if entry else False
        state["dirty"] = False
        state["drag_i"] = -1
        state["hover_i"] = -1
        state["msg"] = ""
        bgr = imread_u(os.path.join(img_dir, fn))
        if bgr is not None and (bgr.shape[1] != 320 or bgr.shape[0] != 240):
            bgr = cv2.resize(bgr, (320, 240), interpolation=cv2.INTER_AREA)
        state["bgr"] = bgr

    def save_cur(mark_verified: bool | None = None):
        fn = files[idx]
        prev = images_map.get(fn, {})
        if mark_verified is True:
            images_map[fn] = {"balls": list(state["pts"]), "verified": True, "skipped": False}
            state["skipped"] = False
            state["dirty"] = False
            save_labels(lbl_path, data)
        elif mark_verified is False:
            images_map[fn] = {"balls": list(state["pts"]), "verified": False, "skipped": state["skipped"]}
            state["dirty"] = False
            save_labels(lbl_path, data)
        elif state["dirty"]:
            # Preserve existing verified flag if editing an already-verified image
            images_map[fn] = {
                "balls": list(state["pts"]),
                "verified": bool(prev.get("verified", False)),
                "skipped": state["skipped"],
            }
            state["dirty"] = False
            save_labels(lbl_path, data)

    def on_mouse(event, x, y, flags, param):
        state["mouse_xy"] = (x, y)
        if event == cv2.EVENT_MOUSEMOVE:
            if state["drag_i"] >= 0 and state["drag_i"] < len(state["pts"]):
                qx = round(max(0.0, min(319.5, x / float(SCALE))), 1)
                qy = round(max(0.0, min(239.5, (y - HDR_H) / float(SCALE))), 1)
                state["pts"][state["drag_i"]]["x"] = qx
                state["pts"][state["drag_i"]]["y"] = qy
                state["dirty"] = True
                state["hover_i"] = state["drag_i"]
            else:
                state["hover_i"] = find_nearest_pt(x, y)
            return

        if event == cv2.EVENT_LBUTTONUP:
            if state["drag_i"] >= 0:
                state["msg"] = f"Moved point #{state['drag_i']+1}"
                state["drag_i"] = -1
            return

        if y < HDR_H:
            return
        qx = round(x / float(SCALE), 1)
        qy = round((y - HDR_H) / float(SCALE), 1)
        if not (0 <= qx < 320 and 0 <= qy < 240):
            return

        hit = find_nearest_pt(x, y)
        if event == cv2.EVENT_MBUTTONDOWN:
            if hit >= 0:
                rem = state["pts"].pop(hit)
                state["dirty"] = True
                state["hover_i"] = -1
                state["msg"] = f"Deleted {rem['cls']} ({rem['x']},{rem['y']})"
            return

        if event == cv2.EVENT_LBUTTONDOWN:
            if hit >= 0:
                # Grab existing point to drag/adjust
                state["drag_i"] = hit
                state["hover_i"] = hit
                state["msg"] = f"Dragging #{hit+1} ({state['pts'][hit]['cls']})"
            else:
                state["pts"].append({"cls": "white", "x": qx, "y": qy})
                state["dirty"] = True
                state["hover_i"] = len(state["pts"]) - 1
                state["msg"] = f"Added WHITE ({qx},{qy})"
        elif event == cv2.EVENT_RBUTTONDOWN:
            if hit >= 0:
                # Right-click on existing point: quick delete if same class or toggle?
                # Keep right-click on existing point as DELETE for easy 2-button mouse correction!
                rem = state["pts"].pop(hit)
                state["dirty"] = True
                state["hover_i"] = -1
                state["msg"] = f"Deleted {rem['cls']} ({rem['x']},{rem['y']})"
            else:
                state["pts"].append({"cls": "orange", "x": qx, "y": qy})
                state["dirty"] = True
                state["hover_i"] = len(state["pts"]) - 1
                state["msg"] = f"Added ORANGE ({qx},{qy})"

    win = "FOMO Ball Labeler & Corrector"
    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(win, on_mouse)
    load_cur()

    while True:
        fn = files[idx]
        bgr = state["bgr"]
        if bgr is None:
            idx = (idx + 1) % len(files)
            load_cur()
            continue

        canvas = cv2.copyMakeBorder(
            cv2.resize(bgr, (320 * SCALE, 240 * SCALE), interpolation=cv2.INTER_NEAREST),
            HDR_H, 0, 0, 0, cv2.BORDER_CONSTANT, value=(24, 24, 24),
        )
        # Horizon line y=73
        hy = HDR_H + 73 * SCALE
        cv2.line(canvas, (0, hy), (320 * SCALE, hy), (0, 200, 200), 1)

        # Draw points
        for i, p in enumerate(state["pts"]):
            px = int(round(p["x"] * SCALE))
            py = HDR_H + int(round(p["y"] * SCALE))
            is_hov = (i == state["hover_i"])
            col = (255, 255, 0) if p["cls"] == "white" else (0, 140, 255)
            cv2.circle(canvas, (px, py), 11, col, 2)
            cv2.circle(canvas, (px, py), 2, col, -1)
            if is_hov:
                cv2.circle(canvas, (px, py), 16, (60, 60, 255), 2)
            lbl_txt = f"{i+1}:{p['cls'][0].upper()}"
            cv2.putText(canvas, lbl_txt, (px + 13, py + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.52, col, 2)

        if state["skipped"]:
            cv2.putText(canvas, "SKIPPED (excluded from training)", (240, HDR_H + 360),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)

        verified_cnt = sum(1 for f in files if f in images_map and images_map[f].get("verified", False))
        skipped_cnt = sum(1 for f in files if f in images_map and images_map[f].get("skipped", False))
        w_cnt = sum(1 for p in state["pts"] if p["cls"] == "white")
        o_cnt = sum(1 for p in state["pts"] if p["cls"] == "orange")
        ent = images_map.get(fn)
        if state["skipped"]:
            tag, tcol = "SKIP", (80, 80, 255)
        elif ent and ent.get("verified", False):
            tag, tcol = "VERIFIED", (0, 255, 120)
        elif ent:
            tag, tcol = "DRAFT", (255, 220, 80)
        else:
            tag, tcol = "NEW", (180, 180, 180)

        hdr1 = f"[{idx+1}/{len(files)}] {tag} (ok={verified_cnt} skip={skipped_cnt}) | W={w_cnt} O={o_cnt} | {fn}"
        if state["msg"]:
            hdr1 += f"  >> {state['msg']}"
        hdr2 = "L:White/Drag  R:Orange/DelPt  T:ToggleW/O  R/Del:DelPt  SPACE:Confirm+Next  A/D:Prev/Next  Z:Undo  C:Clear  P:Prelabel  X:Skip  Q:Quit"
        cv2.putText(canvas, hdr1, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.50, tcol, 1)
        cv2.putText(canvas, hdr2, (8, 43), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (210, 210, 210), 1)

        cv2.imshow(win, canvas)
        k_raw = cv2.waitKeyEx(20)
        if k_raw < 0:
            continue
        k = k_raw & 0xFF

        if k in (ord("q"), ord("Q"), 27):
            save_cur(mark_verified=None)
            break
        elif k in (ord("z"), ord("Z")):
            if state["pts"]:
                rem = state["pts"].pop()
                state["dirty"] = True
                state["hover_i"] = -1
                state["msg"] = f"Undo {rem['cls']}"
        elif k in (ord("c"), ord("C")):
            state["pts"].clear()
            state["dirty"] = True
            state["hover_i"] = -1
            state["msg"] = "Cleared all points"
        elif k in (ord("r"), ord("R"), 8) or k_raw in (3014656, 65535):  # R / Backspace / Delete
            hi = state["hover_i"]
            if 0 <= hi < len(state["pts"]):
                rem = state["pts"].pop(hi)
                state["dirty"] = True
                state["hover_i"] = -1
                state["msg"] = f"Deleted #{hi+1} ({rem['cls']})"
        elif k in (ord("t"), ord("T")):
            hi = state["hover_i"]
            if 0 <= hi < len(state["pts"]):
                old_c = state["pts"][hi]["cls"]
                new_c = "orange" if old_c == "white" else "white"
                state["pts"][hi]["cls"] = new_c
                state["dirty"] = True
                state["msg"] = f"Toggled #{hi+1}: {old_c} -> {new_c}"
        elif k in (ord("p"), ord("P")):
            if detect_orange is not None and detect_white is not None:
                oranges = detect_orange(bgr)
                whites = detect_white(bgr, oranges)
                state["pts"] = [{"cls": "white", "x": x, "y": y} for x, y in whites]
                state["pts"] += [{"cls": "orange", "x": x, "y": y} for x, y in oranges]
                state["dirty"] = True
                state["msg"] = f"Prelabel: W={len(whites)} O={len(oranges)}"
        elif k in (ord("v"), ord("V")):
            state["skipped"] = False
            save_cur(mark_verified=False)
            state["msg"] = "Un-verified (back to DRAFT)"
        elif k in (ord("x"), ord("X")):
            state["skipped"] = not state["skipped"]
            images_map[fn] = {"balls": list(state["pts"]), "verified": False, "skipped": state["skipped"]}
            state["dirty"] = False
            save_labels(lbl_path, data)
            state["msg"] = "Marked SKIP" if state["skipped"] else "Un-skipped"
        elif k in (ord(" "), 13):  # SPACE or Enter = explicit VERIFY + next
            save_cur(mark_verified=True)
            if idx + 1 < len(files):
                idx += 1
                load_cur()
            else:
                state["msg"] = "Confirmed last image!"
        elif k in (ord("d"), ord("D")) or k_raw == 2555904:  # D or Right arrow = browse next
            save_cur(mark_verified=None)
            if idx + 1 < len(files):
                idx += 1
                load_cur()
        elif k in (ord("a"), ord("A")) or k_raw == 2424832:  # A or Left arrow = browse prev
            save_cur(mark_verified=None)
            if idx > 0:
                idx -= 1
                load_cur()
        elif k in (ord("u"), ord("U")):
            save_cur(mark_verified=None)
            for step in range(1, len(files) + 1):
                cand = (idx + step) % len(files)
                ce = images_map.get(files[cand])
                if not ce or (not ce.get("verified", False) and not ce.get("skipped", False)):
                    idx = cand
                    load_cur()
                    break

    cv2.destroyAllWindows()
    tot_v = sum(1 for v in images_map.values() if v.get("verified", False))
    tot_s = sum(1 for v in images_map.values() if v.get("skipped", False))
    tot_w = sum(1 for v in images_map.values() if v.get("verified", False) for p in v.get("balls", []) if p["cls"] == "white")
    tot_o = sum(1 for v in images_map.values() if v.get("verified", False) for p in v.get("balls", []) if p["cls"] == "orange")
    tot_empty = sum(1 for v in images_map.values() if v.get("verified", False) and not v.get("balls"))
    print(f"Saved {lbl_path}: verified={tot_v} (white={tot_w}, orange={tot_o}, empty={tot_empty}), skipped={tot_s}")


if __name__ == "__main__":
    main()
