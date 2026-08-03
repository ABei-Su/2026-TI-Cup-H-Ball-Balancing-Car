"""Visual QA for teacher false positives and missed small steel balls."""

from __future__ import annotations

import os
from pathlib import Path

import cv2
import numpy as np

from evaluate_teacher_v15 import (
    DEFAULT_DATA, DEFAULT_MODEL, greedy_match, read_image, read_yolo_labels,
)

PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def square_crop(image, box, side=128):
    h, w = image.shape[:2]
    x1, y1, x2, y2 = box
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    radius = max(side / 2, 1.8 * max(x2 - x1, y2 - y1))
    xa, ya = max(0, int(cx - radius)), max(0, int(cy - radius))
    xb, yb = min(w, int(cx + radius)), min(h, int(cy + radius))
    crop = image[ya:yb, xa:xb]
    return cv2.resize(crop, (192, 192), interpolation=cv2.INTER_AREA)


def sheet(items, columns=8):
    cell = 192
    rows = (len(items) + columns - 1) // columns
    canvas = np.full((rows * cell, columns * cell, 3), 36, np.uint8)
    for i, item in enumerate(items):
        y, x = divmod(i, columns)
        canvas[y * cell:(y + 1) * cell, x * cell:(x + 1) * cell] = item
    return canvas


def main():
    out = PROJECT / "tests" / "v15_teacher_error_audit"
    out.mkdir(parents=True, exist_ok=True)
    model = YOLO(str(DEFAULT_MODEL))
    false = []
    missed = []
    for image_path in sorted((DEFAULT_DATA / "images").iterdir()):
        label = DEFAULT_DATA / "labels" / f"{image_path.stem}.txt"
        if not label.exists() or not label.read_text(
                encoding="utf-8", errors="ignore").strip():
            continue
        image = read_image(image_path)
        gt = read_yolo_labels(label, image.shape[1], image.shape[0])
        result = model.predict(image, imgsz=640, conf=0.05, iou=0.50,
                               max_det=1000, device=0, half=True,
                               verbose=False)[0]
        boxes = result.boxes.xyxy.cpu().numpy()
        scores = result.boxes.conf.cpu().numpy()
        _, _, _, matched = greedy_match(gt, boxes, scores, 0.50)
        overlaps = np.zeros((len(boxes), len(gt)), np.float32)
        if len(boxes) and len(gt):
            from evaluate_teacher_v15 import iou_matrix
            overlaps = iou_matrix(boxes, gt)
        for box, score, row in zip(boxes, scores, overlaps):
            if score < 0.40 or (len(row) and row.max() >= 0.50):
                continue
            crop = square_crop(image, box)
            cv2.putText(crop, f"FP? {score:.2f}", (3, 18),
                        cv2.FONT_HERSHEY_SIMPLEX, .50, (0, 0, 255), 1,
                        cv2.LINE_AA)
            false.append((float(score), crop))
        if len(gt):
            sides = np.minimum(gt[:, 2] - gt[:, 0], gt[:, 3] - gt[:, 1])
            for box, hit, side in zip(gt, matched, sides):
                if hit or side >= 24:
                    continue
                crop = square_crop(image, box)
                cv2.putText(crop, f"MISS {side:.0f}px", (3, 18),
                            cv2.FONT_HERSHEY_SIMPLEX, .50, (0, 255, 255), 1,
                            cv2.LINE_AA)
                missed.append((float(side), crop))
    false = [item[1] for item in sorted(false, key=lambda x: -x[0])[:160]]
    missed = [item[1] for item in sorted(missed, key=lambda x: x[0])[:160]]
    cv2.imwrite(str(out / "high_score_false_positive_review.jpg"),
                sheet(false), [cv2.IMWRITE_JPEG_QUALITY, 96])
    cv2.imwrite(str(out / "small_ball_miss_review.jpg"),
                sheet(missed), [cv2.IMWRITE_JPEG_QUALITY, 96])
    print(f"false_review={len(false)} missed_review={len(missed)}")
    print(out)


if __name__ == "__main__":
    main()
