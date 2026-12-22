#!/usr/bin/env python3
"""prelabel_balls.py -- Auto-prelabel unlabeled dataset images using OpenCV LAB heuristics.

Writes predictions into labels.json with `"verified": false` so the user can
rapidly review & fix them in label_balls.py (SPACE to accept, Z/C/click to edit).
Never overwrites already-verified images.
"""

from __future__ import annotations

import argparse
import json
import os
import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, os.pardir, os.pardir))
DEFAULT_DATASET = os.path.join(ROOT, "05_数据与日志", "dataset_balls")


def imread_u(path: str):
    data = np.fromfile(path, dtype=np.uint8)
    return cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None


def detect_orange(bgr: np.ndarray):
    """Detect orange ping-pong ball(s) in ground band y >= 73 via OpenCV CIE-LAB."""
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
    # OpenCV LAB: L in [0..255] (~2.55*L_omv), a,b centered at 128
    L = lab[:, :, 0].astype(np.int16)
    a = lab[:, :, 1].astype(np.int16) - 128
    b = lab[:, :, 2].astype(np.int16) - 128
    mask = ((L >= 55) & (a >= 14) & (b >= 22)).astype(np.uint8) * 255
    mask[:73, :] = 0
    n, cc, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    hits = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if area < 10 or area > 900 or w < 3 or h < 3:
            continue
        asp = max(w, h) / float(min(w, h))
        fill = area / float(w * h)
        if asp > 1.75 or fill < 0.45:
            continue
        cx, cy = float(cents[i][0]), float(cents[i][1])
        # Score by chroma * area
        sub = lab[y:y+h, x:x+w]
        chroma = float(np.mean(sub[:, :, 1].astype(np.float32) - 128 + sub[:, :, 2].astype(np.float32) - 128))
        hits.append((chroma * area, round(cx, 1), round(cy, 1)))
    hits.sort(reverse=True)
    # Keep top 2 non-overlapping
    out = []
    for _, cx, cy in hits:
        if all(abs(cx - ox) + abs(cy - oy) > 16 for ox, oy in out):
            out.append((cx, cy))
            if len(out) >= 2:
                break
    return out


def detect_white(bgr: np.ndarray, orange_pts):
    """Detect white ping-pong ball(s) via multi-slice L + 4-side isolated island gate."""
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
    L_omv = lab[:, :, 0].astype(np.float32) * (100.0 / 255.0)
    a_omv = lab[:, :, 1].astype(np.float32) - 128.0
    b_omv = lab[:, :, 2].astype(np.float32) - 128.0
    neutral = (np.abs(a_omv) <= 13.0) & (np.abs(b_omv) <= 14.0)

    cands = []
    pad = 5
    for lo in (46, 54, 62, 70, 76, 82):
        mask = ((L_omv >= lo) & neutral).astype(np.uint8) * 255
        mask[:73, :] = 0
        n, cc, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < 10 or area > 700 or w < 3 or h < 3:
                continue
            if x < pad or y < pad or x + w + pad > 320 or y + h + pad > 240:
                continue
            asp = max(w, h) / float(min(w, h))
            fill = area / float(w * h)
            if asp > 1.55 or fill < 0.52:
                continue
            cx, cy = float(cents[i][0]), float(cents[i][1])
            if any(abs(cx - ox) + abs(cy - oy) < 14 for ox, oy in orange_pts):
                continue
            # 4-side isolated island + floor uniformity check
            patch = L_omv[y:y+h, x:x+w]
            lb = float(np.mean(patch))
            luq = float(np.percentile(patch, 75))
            ab = float(np.mean(a_omv[y:y+h, x:x+w]))
            bb = float(np.mean(b_omv[y:y+h, x:x+w]))
            if abs(ab) > 12.0 or abs(bb) > 14.0:
                continue
            sl = float(np.mean(L_omv[y:y+h, x-pad:x]))
            sr = float(np.mean(L_omv[y:y+h, x+w:x+w+pad]))
            st = float(np.mean(L_omv[y-pad:y, x:x+w]))
            sb = float(np.mean(L_omv[y+h:y+h+pad, x:x+w]))
            if abs(sl - sr) > 16.0:
                continue
            sides = (sl, sr, st, sb)
            if (max(sides) - min(sides)) > 22.0:
                continue
            dl4 = lb - max(sides)
            dluq = luq - max(sides)
            if dl4 < 3.5 or dluq < 8.0:
                continue
            cands.append((dluq * 10.0 + area, round(cx, 1), round(cy, 1)))
    cands.sort(reverse=True)
    out = []
    for _, cx, cy in cands:
        if all(abs(cx - wx) + abs(cy - wy) > 14 for wx, wy in out):
            out.append((cx, cy))
            if len(out) >= 2:
                break
    return out


def main():
    ap = argparse.ArgumentParser(description="Auto-prelabel unverified dataset images")
    ap.add_argument("--dataset", default=DEFAULT_DATASET)
    args = ap.parse_args()

    img_dir = os.path.join(args.dataset, "images")
    lbl_path = os.path.join(args.dataset, "labels.json")
    if os.path.isfile(lbl_path):
        with open(lbl_path, "r", encoding="utf-8-sig") as f:
            data = json.load(f)
    else:
        data = {"classes": ["white", "orange"], "images": {}}
    images_map = data.setdefault("images", {})

    files = sorted(f for f in os.listdir(img_dir) if f.lower().endswith((".jpg", ".jpeg", ".png", ".bmp")))
    added = 0
    cnt_w = 0
    cnt_o = 0
    cnt_empty = 0
    for fn in files:
        if fn in images_map and images_map[fn].get("verified", False):
            continue
        bgr = imread_u(os.path.join(img_dir, fn))
        if bgr is None:
            continue
        if bgr.shape[1] != 320 or bgr.shape[0] != 240:
            bgr = cv2.resize(bgr, (320, 240), interpolation=cv2.INTER_AREA)
        oranges = detect_orange(bgr)
        whites = detect_white(bgr, oranges)
        balls = [{"cls": "white", "x": x, "y": y} for x, y in whites]
        balls += [{"cls": "orange", "x": x, "y": y} for x, y in oranges]
        images_map[fn] = {"balls": balls, "verified": False}
        added += 1
        cnt_w += len(whites)
        cnt_o += len(oranges)
        if not balls:
            cnt_empty += 1

    tmp = lbl_path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    os.replace(tmp, lbl_path)
    print(f"Pre-labeled {added} images (kept verified untouched): white={cnt_w}, orange={cnt_o}, empty={cnt_empty}")


if __name__ == "__main__":
    main()
