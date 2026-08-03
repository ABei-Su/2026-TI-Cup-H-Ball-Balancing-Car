"""Regression of selected V15 models on all recovered user videos."""

from __future__ import annotations

import json
import os
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))
from ultralytics import YOLO

FRAMES = PROJECT / "tests" / "maix_screen_frames"
MODELS = {
    "v14_epoch0": PROJECT / "runs" / "steel_ball_user_v14" /
        "weights" / "epoch0.pt",
    "v15_refine_epoch2": PROJECT / "runs" / "steel_ball_user_v15_refine" /
        "weights" / "epoch2.pt",
    "v15_comp_epoch3": PROJECT / "runs" /
        "steel_ball_user_v15_competition" / "weights" / "epoch3.pt",
    "v15_onnx_640x480": PROJECT / "artifacts" /
        "steel_ball_yolo11_v15_640x480.onnx",
}
THRESHOLDS = (0.50, 0.55, 0.60, 0.65, 0.70)


def load_frames(name):
    return [image for image in (
        cv2.imread(str(path)) for path in sorted((FRAMES / name).glob("*.jpg"))
    ) if image is not None]


def predict(model, frames, batch_size=48):
    output = []
    for start in range(0, len(frames), batch_size):
        batch = frames[start:start + batch_size]
        results = model.predict(
            batch, imgsz=(480, 640), conf=0.05, iou=0.50, max_det=100,
            batch=len(batch), device="cpu", half=False, verbose=False)
        for result in results:
            boxes = result.boxes.xyxy.cpu().numpy()
            scores = result.boxes.conf.cpu().numpy()
            rows = []
            for box, score in zip(boxes, scores):
                x1, y1, x2, y2 = map(float, box)
                w, h = x2 - x1, y2 - y1
                aspect = w / max(h, 1e-9)
                if (min(w, h) >= 4 and 0.55 <= aspect <= 1.82 and
                        w * h <= 0.80 * 320 * 256):
                    rows.append((x1, y1, x2, y2, float(score)))
            output.append(rows)
    return output


def summary(rows, threshold):
    active = [any(item[4] >= threshold for item in row) for row in rows]
    streak = max_streak = locks = 0
    previous = None
    for row in rows:
        candidates = [item for item in row if item[4] >= threshold]
        if not candidates:
            streak, previous = 0, None
            continue
        best = max(candidates, key=lambda item: item[4])
        current = ((best[0] + best[2]) * 0.5,
                   (best[1] + best[3]) * 0.5,
                   max(best[2] - best[0], best[3] - best[1]))
        if previous is not None:
            distance = ((current[0] - previous[0]) ** 2 +
                        (current[1] - previous[1]) ** 2) ** 0.5
            scale = max(current[2], previous[2]) / max(
                1.0, min(current[2], previous[2]))
            matched = (distance <= 0.60 * max(current[2], previous[2]) + 4
                       and scale <= 1.65)
        else:
            matched = False
        streak = streak + 1 if matched else 1
        previous = current
        max_streak = max(max_streak, streak)
        locks += int(streak == 4)
    return {
        "frames": len(rows),
        "active_frames": int(sum(active)),
        "active_rate": sum(active) / max(1, len(active)),
        "max_score": max((item[4] for row in rows for item in row), default=0),
        "detections": sum(sum(item[4] >= threshold for item in row)
                          for row in rows),
        "max_consistent_streak": max_streak,
        "four_frame_locks": locks,
    }


def main():
    categories = {
        name: load_frames(name)
        for name in ("no_ball", "new_2", "product", "large", "new_1")
    }
    report = {}
    for name, path in MODELS.items():
        model = YOLO(str(path))
        batch_size = 1 if path.suffix.lower() == ".onnx" else 48
        predictions = {key: predict(model, frames, batch_size)
                       for key, frames in categories.items()}
        report[name] = {
            f"{threshold:.2f}": {
                key: summary(rows, threshold)
                for key, rows in predictions.items()
            } for threshold in THRESHOLDS
        }
        print(name, report[name]["0.60"], flush=True)
    output = PROJECT / "tests" / "v15_all_video_regression.json"
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2),
                      encoding="utf-8")
    print(output)


if __name__ == "__main__":
    main()
