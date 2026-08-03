"""Rank V15 checkpoints on the user's positive and held-out no-ball video."""

from __future__ import annotations

import json
import os
from pathlib import Path

import cv2
import numpy as np

from maix_screen_roi import detect_preview_quad, warp_preview


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


VIDEO = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07\404f5f07c14a228431420a45d1ffd674.mp4")
MODELS = {
    "supplied_640": Path(
        r"training\钢球\steelball_yolo11n_640_best.pt"),
    "v15_full_epoch0": PROJECT / "runs" / "steel_ball_user_v15" /
        "weights" / "epoch0.pt",
    **{
        f"v15_refine_epoch{i}": PROJECT / "runs" /
        "steel_ball_user_v15_refine" / "weights" / f"epoch{i}.pt"
        for i in range(4)
    },
    **{
        f"v15_comp_epoch{i}": PROJECT / "runs" /
        "steel_ball_user_v15_competition" / "weights" / f"epoch{i}.pt"
        for i in range(4)
    },
}
THRESHOLDS = (0.30, 0.40, 0.50, 0.55, 0.60, 0.65, 0.70, 0.75, 0.80)


def recover():
    cap = cv2.VideoCapture(str(VIDEO))
    previous = None
    frames = []
    index = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        quad = detect_preview_quad(frame, previous)
        if quad is not None:
            previous = quad
            frames.append((index, warp_preview(frame, quad)))
        index += 1
    cap.release()
    return frames


def plausible(box, width=320, height=256):
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    aspect = w / max(h, 1e-9)
    return (
        min(w, h) >= 4 and 0.55 <= aspect <= 1.82 and
        w * h <= 0.80 * width * height and
        max(w, h) <= 0.92 * max(width, height)
    )


def same_track(a, b):
    if a is None or b is None:
        return False
    ax, ay, ad = a
    bx, by, bd = b
    distance = ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5
    scale = max(ad, bd) / max(1.0, min(ad, bd))
    return distance <= 0.60 * max(ad, bd) + 4 and scale <= 1.65


def four_frame_false_locks(records, threshold):
    hits = 0
    previous = None
    locks = 0
    for record in records:
        candidates = [item for item in record if item[4] >= threshold]
        if not candidates:
            hits, previous = 0, None
            continue
        best = max(candidates, key=lambda item: item[4])
        current = ((best[0] + best[2]) * 0.5,
                   (best[1] + best[3]) * 0.5,
                   max(best[2] - best[0], best[3] - best[1]))
        hits = hits + 1 if same_track(previous, current) else 1
        previous = current
        if hits == 4:
            locks += 1
    return locks


def summarize(indices, predictions):
    positive_positions = [i for i, frame_index in enumerate(indices)
                          if 0 <= frame_index <= 260]
    negative_positions = [i for i, frame_index in enumerate(indices)
                          if 353 <= frame_index <= 389]
    result = {}
    for threshold in THRESHOLDS:
        positive = [predictions[i] for i in positive_positions]
        negative = [predictions[i] for i in negative_positions]
        positive_hits = [any(item[4] >= threshold for item in row)
                         for row in positive]
        negative_hits = [any(item[4] >= threshold for item in row)
                         for row in negative]
        large_hits = [any(item[4] >= threshold and
                          max(item[2] - item[0], item[3] - item[1]) >= 34
                          for item in row) for row in positive]
        result[f"{threshold:.2f}"] = {
            "positive_frames": len(positive),
            "positive_detect_rate": sum(positive_hits) / max(1, len(positive)),
            "positive_large_box_rate": sum(large_hits) / max(1, len(positive)),
            "holdout_negative_frames": len(negative),
            "holdout_negative_fp_frames": int(sum(negative_hits)),
            "holdout_negative_fp_rate": sum(negative_hits) / max(1, len(negative)),
            "holdout_four_frame_false_locks": four_frame_false_locks(
                negative, threshold),
            "holdout_max_score": max(
                (item[4] for row in negative for item in row), default=0.0),
        }
    return result


def main():
    recovered = recover()
    indices = [item[0] for item in recovered]
    images = [item[1] for item in recovered]
    report = {
        "video": str(VIDEO),
        "recovered_frames": len(recovered),
        "positive_definition": "frame 0..260, steel-ball product shown",
        "holdout_negative_definition": (
            "frame 353..389, no ball, excluded from training"),
        "models": {},
    }
    for name, path in MODELS.items():
        if not path.exists():
            continue
        model = YOLO(str(path))
        predictions = []
        for start in range(0, len(images), 48):
            batch = images[start:start + 48]
            results = model.predict(
                batch, imgsz=640, conf=0.05, iou=0.50, max_det=80,
                batch=len(batch), device=0, half=True, verbose=False)
            for result in results:
                boxes = result.boxes.xyxy.cpu().numpy()
                scores = result.boxes.conf.cpu().numpy()
                predictions.append([
                    (*map(float, box), float(score))
                    for box, score in zip(boxes, scores)
                    if plausible(box)
                ])
        report["models"][name] = summarize(indices, predictions)
        print(name, report["models"][name]["0.60"], flush=True)
    destination = PROJECT / "tests" / "v15_video_model_sweep.json"
    destination.write_text(json.dumps(report, ensure_ascii=False, indent=2),
                           encoding="utf-8")
    print(destination)


if __name__ == "__main__":
    main()
