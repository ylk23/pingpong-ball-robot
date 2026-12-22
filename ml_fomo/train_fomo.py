#!/usr/bin/env python3
"""train_fomo.py -- Local FOMO (stride-8 heatmap CNN) trainer & int8 TFLite exporter.

Trains a compact depthwise-separable FCN (MobileNet-style) directly for OpenMV H7 Plus
`ml.Model` + `ml.postprocessing.edgeimpulse.Fomo`.

Input : (1, H, W, 3) RGB float [0, 1] -> full-integer int8 TFLite (default 120x160, exact 4:3 QVGA/2)
Output: (1, H/8, W/8, 3) softmax probabilities -> [0=background, 1=white, 2=orange]

Usage (using the local venv):
  .venv\\Scripts\\python.exe -B train_fomo.py --dataset "d:\\捡球机器人\\05_数据与日志\\dataset_balls" --epochs 80
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import random
import sys
import time

import cv2
import numpy as np


def imread_u(path: str):
    data = np.fromfile(path, dtype=np.uint8)
    return cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None


def imwrite_u(path: str, img: np.ndarray):
    ext = os.path.splitext(path)[1] or ".png"
    ok, buf = cv2.imencode(ext, img)
    if ok:
        buf.tofile(path)

os.environ.setdefault("TF_CPP_MIN_LOG_LEVEL", "2")
import tensorflow as tf  # noqa: E402
from tensorflow import keras  # noqa: E402
from tensorflow.keras import layers  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, os.pardir, os.pardir))
DEFAULT_DATASET = os.path.join(ROOT, "05_数据与日志", "dataset_balls")
DEFAULT_OUT = os.path.join(HERE, "models")

CLASS_MAP = {"white": 1, "orange": 2}
CLASS_NAMES = ["background", "white", "orange"]


def build_fomo_model(in_h: int = 120, in_w: int = 160, width_mult: float = 1.0) -> keras.Model:
    """Stride-8 depthwise-separable FOMO backbone using strictly TFLite-Micro builtin ops."""
    c = lambda ch: max(8, int(round(ch * width_mult)))

    def dw_sep(x, filters: int, stride: int = 1, name: str = ""):
        x = layers.DepthwiseConv2D(3, strides=stride, padding="same", use_bias=False, name=f"{name}_dw")(x)
        x = layers.BatchNormalization(name=f"{name}_dw_bn")(x)
        x = layers.ReLU(6.0, name=f"{name}_dw_relu")(x)
        x = layers.Conv2D(filters, 1, strides=1, padding="same", use_bias=False, name=f"{name}_pw")(x)
        x = layers.BatchNormalization(name=f"{name}_pw_bn")(x)
        x = layers.ReLU(6.0, name=f"{name}_pw_relu")(x)
        return x

    inp = keras.Input(shape=(in_h, in_w, 3), name="rgb_input")
    # Stage 0: stride 2 -> (H/2, W/2)
    x = layers.Conv2D(c(16), 3, strides=2, padding="same", use_bias=False, name="stem_conv")(inp)
    x = layers.BatchNormalization(name="stem_bn")(x)
    x = layers.ReLU(6.0, name="stem_relu")(x)
    # Stage 1: stride 1 -> (H/2, W/2)
    x = dw_sep(x, c(24), stride=1, name="b1")
    # Stage 2: stride 2 -> (H/4, W/4)
    x = dw_sep(x, c(32), stride=2, name="b2a")
    x = dw_sep(x, c(32), stride=1, name="b2b")
    # Stage 3: stride 2 -> (H/8, W/8)
    x = dw_sep(x, c(48), stride=2, name="b3a")
    x = dw_sep(x, c(48), stride=1, name="b3b")
    # FOMO head (1x1 conv -> 3-class softmax)
    x = layers.Conv2D(c(32), 1, strides=1, padding="same", use_bias=False, name="head_conv")(x)
    x = layers.BatchNormalization(name="head_bn")(x)
    x = layers.ReLU(6.0, name="head_relu")(x)
    x = layers.Dropout(0.15, name="head_drop")(x)
    logits = layers.Conv2D(3, 1, strides=1, padding="same", name="logits")(x)
    probs = layers.Softmax(axis=-1, name="fomo_probs")(logits)
    return keras.Model(inp, probs, name="pingpong_fomo")


def load_dataset(dataset_dir: str):
    lbl_path = os.path.join(dataset_dir, "labels.json")
    img_dir = os.path.join(dataset_dir, "images")
    if not os.path.isfile(lbl_path):
        raise FileNotFoundError(f"labels.json not found: {lbl_path} (run label_balls.py first)")
    with open(lbl_path, "r", encoding="utf-8-sig") as f:
        data = json.load(f)
    samples = []
    for fn, entry in sorted(data.get("images", {}).items()):
        if not entry.get("verified", True) or entry.get("skipped", False):
            continue
        p = os.path.join(img_dir, fn)
        if not os.path.isfile(p):
            continue
        bgr = imread_u(p)
        if bgr is None:
            continue
        if bgr.shape[1] != 320 or bgr.shape[0] != 240:
            bgr = cv2.resize(bgr, (320, 240), interpolation=cv2.INTER_AREA)
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        balls = []
        for b in entry.get("balls", []):
            cid = CLASS_MAP.get(b.get("cls"))
            if cid is not None:
                balls.append((cid, float(b["x"]), float(b["y"])))
        samples.append({"file": fn, "rgb": rgb, "balls": balls})
    return samples


def extract_ball_patches(samples):
    """Extract small circular-feathered patches of real labeled balls for copy-paste aug."""
    patches = {1: [], 2: []}
    for s in samples:
        rgb = s["rgb"]
        for cid, cx, cy in s["balls"]:
            # Approximate radius in QVGA from row y (500mm mount: r ~ 3..11 px)
            rad = int(max(4, min(11, round(3.0 + max(0.0, cy - 70.0) * 0.045))))
            x0, y0 = int(round(cx)) - rad, int(round(cy)) - rad
            x1, y1 = x0 + 2 * rad + 1, y0 + 2 * rad + 1
            if x0 < 0 or y0 < 0 or x1 > 320 or y1 > 240:
                continue
            patch = rgb[y0:y1, x0:x1].copy()
            if patch.shape[0] == patch.shape[1] and patch.shape[0] >= 9:
                patches[cid].append(patch)
    return patches


def paste_ball(rgb: np.ndarray, patch: np.ndarray, cx: int, cy: int):
    ph, pw = patch.shape[:2]
    r = ph // 2
    x0, y0 = cx - r, cy - r
    x1, y1 = x0 + pw, y0 + ph
    if x0 < 2 or y0 < 73 or x1 > 318 or y1 > 236:
        return False
    yy, xx = np.ogrid[-r : ph - r, -r : pw - r]
    dist = np.sqrt(xx * xx + yy * yy) / float(max(1, r))
    alpha = np.clip(1.0 - np.maximum(0.0, (dist - 0.65) / 0.35), 0.0, 1.0)[..., None]
    roi = rgb[y0:y1, x0:x1].astype(np.float32)
    blended = roi * (1.0 - alpha) + patch.astype(np.float32) * alpha
    rgb[y0:y1, x0:x1] = np.clip(blended, 0, 255).astype(np.uint8)
    return True


def make_grid_target(balls, in_h: int, in_w: int, stride: int = 8) -> np.ndarray:
    gh, gw = in_h // stride, in_w // stride
    tgt = np.zeros((gh, gw), dtype=np.int32)
    sx = gw / 320.0
    sy = gh / 240.0
    for cid, cx, cy in balls:
        gx = int(max(0, min(gw - 1, math.floor(cx * sx))))
        gy = int(max(0, min(gh - 1, math.floor(cy * sy))))
        tgt[gy, gx] = cid
    return tgt


def augment_sample(rgb_in: np.ndarray, balls_in, patches, rng: random.Random, in_h: int, in_w: int):
    rgb = rgb_in.copy()
    balls = list(balls_in)

    # 1. Optional copy-paste of 0..2 extra real balls in ground band
    # Keep pure empty negative frames 100% ball-free so hard distractors stay pure negatives.
    if balls_in and rng.random() < 0.45:
        for _ in range(rng.randint(1, 2)):
            cid = rng.choice([1, 2])
            if patches.get(cid):
                p = rng.choice(patches[cid])
                # Slight scale jitter
                sc = rng.uniform(0.8, 1.25)
                nh = max(7, int(round(p.shape[0] * sc)) | 1)
                p_rs = cv2.resize(p, (nh, nh), interpolation=cv2.INTER_AREA)
                px = rng.randint(18, 302)
                py = rng.randint(85, 224)
                if all(abs(px - bx) + abs(py - by) > 22 for _, bx, by in balls):
                    if paste_ball(rgb, p_rs, px, py):
                        balls.append((cid, float(px), float(py)))

    # 2. Horizontal flip (50%)
    if rng.random() < 0.5:
        rgb = np.ascontiguousarray(rgb[:, ::-1, :])
        balls = [(cid, 319.0 - bx, by) for cid, bx, by in balls]

    # 3. Small affine shift/scale (+/- 8% shift, 0.92..1.08 scale)
    if rng.random() < 0.7:
        sc = rng.uniform(0.92, 1.08)
        tx = rng.uniform(-24.0, 24.0)
        ty = rng.uniform(-16.0, 16.0)
        M = np.array([[sc, 0.0, tx + (1.0 - sc) * 160.0],
                      [0.0, sc, ty + (1.0 - sc) * 120.0]], dtype=np.float32)
        rgb = cv2.warpAffine(rgb, M, (320, 240), borderMode=cv2.BORDER_REFLECT_101)
        new_balls = []
        for cid, bx, by in balls:
            nx = M[0, 0] * bx + M[0, 2]
            ny = M[1, 1] * by + M[1, 2]
            if 2.0 <= nx <= 318.0 and 2.0 <= ny <= 238.0:
                new_balls.append((cid, nx, ny))
        balls = new_balls

    # 4. Photometric jitter (brightness, contrast, gamma, mild WB shift)
    img_f = rgb.astype(np.float32) / 255.0
    if rng.random() < 0.85:
        gain = rng.uniform(0.65, 1.35)
        bias = rng.uniform(-0.08, 0.08)
        gamma = rng.uniform(0.82, 1.22)
        img_f = np.clip(img_f * gain + bias, 0.0, 1.0)
        img_f = np.power(img_f, gamma)
        wb = np.array([rng.uniform(0.92, 1.08), rng.uniform(0.95, 1.05), rng.uniform(0.92, 1.08)], dtype=np.float32)
        img_f = np.clip(img_f * wb[None, None, :], 0.0, 1.0)

    # 5. Mild Gaussian sensor noise
    if rng.random() < 0.35:
        sigma = rng.uniform(0.005, 0.025)
        img_f = np.clip(img_f + np.random.normal(0.0, sigma, img_f.shape).astype(np.float32), 0.0, 1.0)

    resized = cv2.resize(img_f, (in_w, in_h), interpolation=cv2.INTER_AREA)
    tgt = make_grid_target(balls, in_h, in_w, stride=8)
    return resized, tgt


def make_fomo_loss(obj_weight: float = 25.0):
    weights = tf.constant([1.0, obj_weight, obj_weight], dtype=tf.float32)

    def loss_fn(y_true, y_pred):
        y_true_int = tf.cast(y_true, tf.int32)
        y_oh = tf.one_hot(y_true_int, depth=3)
        y_pred_clip = tf.clip_by_value(y_pred, 1e-6, 1.0 - 1e-6)
        ce = -tf.reduce_sum(y_oh * tf.math.log(y_pred_clip) * weights, axis=-1)
        return tf.reduce_mean(ce)

    return loss_fn


def extract_centroids(prob_map: np.ndarray, thresh: float = 0.5):
    """Extract connected-component centroids from (gh, gw, 3) heatmap -> list of (cid, qx, qy, score)."""
    gh, gw, _ = prob_map.shape
    sx, sy = 320.0 / gw, 240.0 / gh
    dets = []
    for cid in (1, 2):
        mask = (prob_map[:, :, cid] >= thresh).astype(np.uint8)
        n_cc, cc_map = cv2.connectedComponents(mask, connectivity=8)
        for k in range(1, n_cc):
            ys, xs = np.where(cc_map == k)
            sc = prob_map[ys, xs, cid]
            w_sum = float(np.sum(sc))
            gx = float(np.sum(xs * sc) / w_sum) + 0.5
            gy = float(np.sum(ys * sc) / w_sum) + 0.5
            dets.append((cid, gx * sx, gy * sy, float(np.max(sc))))
    return dets


def eval_predictions(samples, preds, thresh: float = 0.5, tol_px: float = 20.0):
    stats = {1: [0, 0, 0], 2: [0, 0, 0]}  # [TP, FP, FN]
    for s, pm in zip(samples, preds):
        dets = extract_centroids(pm, thresh=thresh)
        for cid in (1, 2):
            gts = [(bx, by) for c, bx, by in s["balls"] if c == cid]
            prs = [(px, py) for c, px, py, _ in dets if c == cid]
            matched = set()
            tp = 0
            for px, py in prs:
                best_j, best_d = -1, 1e9
                for j, (bx, by) in enumerate(gts):
                    if j in matched:
                        continue
                    d = math.hypot(px - bx, py - by)
                    if d < best_d:
                        best_d, best_j = d, j
                if best_j >= 0 and best_d <= tol_px:
                    matched.add(best_j)
                    tp += 1
            fp = len(prs) - tp
            fn = len(gts) - tp
            stats[cid][0] += tp
            stats[cid][1] += fp
            stats[cid][2] += fn
    out = {}
    for cid, name in ((1, "white"), (2, "orange")):
        tp, fp, fn = stats[cid]
        prec = tp / max(1, tp + fp)
        rec = tp / max(1, tp + fn)
        f1 = 2 * prec * rec / max(1e-9, prec + rec)
        out[name] = {"tp": tp, "fp": fp, "fn": fn, "precision": round(prec, 4), "recall": round(rec, 4), "f1": round(f1, 4)}
    return out


def export_int8_tflite(model: keras.Model, rep_images: np.ndarray, out_path: str):
    converter = tf.lite.TFLiteConverter.from_keras_model(model)
    converter.optimizations = [tf.lite.Optimize.DEFAULT]

    def rep_gen():
        for i in range(len(rep_images)):
            yield [rep_images[i : i + 1].astype(np.float32)]

    converter.representative_dataset = rep_gen
    converter.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
    converter.inference_input_type = tf.int8
    converter.inference_output_type = tf.int8
    tflite_bytes = converter.convert()
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "wb") as f:
        f.write(tflite_bytes)
    return tflite_bytes


def run_tflite_eval(tflite_bytes: bytes, x_val: np.ndarray):
    interp = tf.lite.Interpreter(model_content=tflite_bytes)
    interp.allocate_tensors()
    in_det = interp.get_input_details()[0]
    out_det = interp.get_output_details()[0]
    in_scale, in_zp = in_det["quantization"]
    out_scale, out_zp = out_det["quantization"]
    preds = []
    for i in range(len(x_val)):
        q_in = np.clip(np.round(x_val[i : i + 1] / in_scale + in_zp), -128, 127).astype(np.int8)
        interp.set_tensor(in_det["index"], q_in)
        interp.invoke()
        q_out = interp.get_tensor(out_det["index"])[0]
        deq = (q_out.astype(np.float32) - out_zp) * out_scale
        preds.append(deq)
    return np.stack(preds, axis=0)


def main():
    ap = argparse.ArgumentParser(description="Train local FOMO model and export OpenMV int8 TFLite")
    ap.add_argument("--dataset", default=DEFAULT_DATASET)
    ap.add_argument("--out", default=DEFAULT_OUT)
    ap.add_argument("--in-w", type=int, default=160)
    ap.add_argument("--in-h", type=int, default=120)
    ap.add_argument("--width-mult", type=float, default=1.0)
    ap.add_argument("--epochs", type=int, default=80)
    ap.add_argument("--steps-per-epoch", type=int, default=32)
    ap.add_argument("--batch-size", type=int, default=16)
    ap.add_argument("--obj-weight", type=float, default=25.0)
    ap.add_argument("--lr", type=float, default=2e-3)
    ap.add_argument("--seed", type=int, default=42)
    args = ap.parse_args()

    random.seed(args.seed)
    np.random.seed(args.seed)
    tf.random.set_seed(args.seed)

    samples = load_dataset(args.dataset)
    if not samples:
        print("ERROR: 0 labeled images found.")
        sys.exit(1)

    n_w = sum(1 for s in samples for c, _, _ in s["balls"] if c == 1)
    n_o = sum(1 for s in samples for c, _, _ in s["balls"] if c == 2)
    n_empty = sum(1 for s in samples if not s["balls"])
    print(f"Loaded {len(samples)} labeled images: white={n_w}, orange={n_o}, empty={n_empty}")
    if len(samples) < 30:
        print("WARNING: fewer than 30 images -- fine for pipeline smoke test, collect >=150 real floor images for field deployment!")

    idx = list(range(len(samples)))
    random.shuffle(idx)
    n_val = max(1, int(round(len(samples) * 0.2))) if len(samples) >= 5 else len(samples)
    val_samples = [samples[i] for i in idx[:n_val]]
    train_samples = [samples[i] for i in idx[n_val:]] if len(samples) >= 5 else samples
    patches = extract_ball_patches(train_samples)
    print(f"Split: train={len(train_samples)}, val={len(val_samples)} | patches: white={len(patches[1])}, orange={len(patches[2])}")

    x_val = np.stack([cv2.resize(s["rgb"].astype(np.float32) / 255.0, (args.in_w, args.in_h), interpolation=cv2.INTER_AREA) for s in val_samples])
    y_val = np.stack([make_grid_target(s["balls"], args.in_h, args.in_w) for s in val_samples])

    model = build_fomo_model(args.in_h, args.in_w, args.width_mult)
    print(f"Model params: {model.count_params():,}  input=({args.in_h},{args.in_w},3)  output={model.output_shape[1:]}")

    opt = keras.optimizers.Adam(learning_rate=keras.optimizers.schedules.CosineDecay(args.lr, args.epochs * args.steps_per_epoch, alpha=0.05))
    model.compile(optimizer=opt, loss=make_fomo_loss(args.obj_weight))

    rng = random.Random(args.seed + 1)

    def batch_gen():
        while True:
            xs, ys = [], []
            for _ in range(args.batch_size):
                s = rng.choice(train_samples)
                x, y = augment_sample(s["rgb"], s["balls"], patches, rng, args.in_h, args.in_w)
                xs.append(x)
                ys.append(y)
            yield np.stack(xs, axis=0), np.stack(ys, axis=0)

    ds = tf.data.Dataset.from_generator(
        batch_gen,
        output_signature=(
            tf.TensorSpec(shape=(args.batch_size, args.in_h, args.in_w, 3), dtype=tf.float32),
            tf.TensorSpec(shape=(args.batch_size, args.in_h // 8, args.in_w // 8), dtype=tf.int32),
        ),
    ).prefetch(2)

    t0 = time.time()
    model.fit(ds, epochs=args.epochs, steps_per_epoch=args.steps_per_epoch, validation_data=(x_val, y_val), verbose=2)
    train_sec = time.time() - t0
    print(f"Training finished in {train_sec:.1f}s")

    # Float32 val metrics
    val_preds_f32 = model.predict(x_val, verbose=0)
    m_f32 = eval_predictions(val_samples, val_preds_f32, thresh=0.5)
    print("Val float32 metrics:", json.dumps(m_f32))

    # Representative dataset (augmented + raw) for int8 calibration
    rep_list = list(x_val)
    for _ in range(min(120, max(40, len(train_samples) * 2))):
        s = rng.choice(train_samples)
        rx, _ = augment_sample(s["rgb"], s["balls"], patches, rng, args.in_h, args.in_w)
        rep_list.append(rx)
    rep_arr = np.stack(rep_list[:150], axis=0)

    os.makedirs(args.out, exist_ok=True)
    tflite_path = os.path.join(args.out, "ball_fomo_int8.tflite")
    tflite_bytes = export_int8_tflite(model, rep_arr, tflite_path)
    sha16 = hashlib.sha256(tflite_bytes).hexdigest()[:16]
    print(f"Exported int8 TFLite: {tflite_path}  ({len(tflite_bytes):,} B, sha256={sha16})")

    # Verify quantized int8 accuracy across thresholds
    val_preds_i8 = run_tflite_eval(tflite_bytes, x_val)
    m_i8 = eval_predictions(val_samples, val_preds_i8, thresh=0.5)
    print("Val int8 @0.50 metrics:", json.dumps(m_i8))
    best_th = 0.5
    best_f1 = -1.0
    for th in (0.35, 0.45, 0.50, 0.55, 0.65, 0.75, 0.85):
        mt = eval_predictions(val_samples, val_preds_i8, thresh=th)
        avg_f1 = 0.5 * (mt["white"]["f1"] + mt["orange"]["f1"])
        print(f"  int8 @{th:.2f}: W(P={mt['white']['precision']:.3f} R={mt['white']['recall']:.3f} F1={mt['white']['f1']:.3f} fp={mt['white']['fp']} fn={mt['white']['fn']}) "
              f"O(P={mt['orange']['precision']:.3f} R={mt['orange']['recall']:.3f} F1={mt['orange']['f1']:.3f} fp={mt['orange']['fp']} fn={mt['orange']['fn']})")
        if avg_f1 > best_f1:
            best_f1 = avg_f1
            best_th = th
    print(f"Best int8 threshold: {best_th:.2f} (avg F1={best_f1:.4f})")

    # Save visual preview overlays for val images
    prev_dir = os.path.join(args.out, "val_preview")
    os.makedirs(prev_dir, exist_ok=True)
    for s, pm in zip(val_samples[:24], val_preds_i8[:24]):
        bgr = cv2.cvtColor(s["rgb"], cv2.COLOR_RGB2BGR)
        for c, bx, by in s["balls"]:
            col = (0, 255, 0)
            cv2.drawMarker(bgr, (int(round(bx)), int(round(by))), col, cv2.MARKER_CROSS, 10, 1)
        for c, px, py, sc in extract_centroids(pm, thresh=0.5):
            col = (255, 255, 0) if c == 1 else (0, 140, 255)
            cv2.circle(bgr, (int(round(px)), int(round(py))), 8, col, 2)
            cv2.putText(bgr, f"{'W' if c==1 else 'O'}:{sc:.2f}", (int(round(px)) + 8, int(round(py))),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, col, 1)
        imwrite_u(os.path.join(prev_dir, s["file"]), bgr)

    meta = {
        "input_h": args.in_h,
        "input_w": args.in_w,
        "stride": 8,
        "grid_h": args.in_h // 8,
        "grid_w": args.in_w // 8,
        "classes": CLASS_NAMES,
        "tflite_bytes": len(tflite_bytes),
        "sha256_16": sha16,
        "train_images": len(train_samples),
        "val_images": len(val_samples),
        "val_metrics_f32": m_f32,
        "val_metrics_int8": m_i8,
    }
    meta_path = os.path.join(args.out, "ball_fomo_meta.json")
    with open(meta_path, "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)
    print(f"Saved metadata: {meta_path}")


if __name__ == "__main__":
    main()
