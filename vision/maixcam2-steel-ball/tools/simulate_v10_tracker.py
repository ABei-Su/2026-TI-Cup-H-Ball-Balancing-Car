"""Sweep a low-cost primary-target tracker for deployment."""

from __future__ import annotations

import json
import os
from itertools import product
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


MODEL = PROJECT / "runs" / "steel_ball_user_v10" / "weights" / "epoch9.pt"
VIDEO_DIR = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07"
)
VIDEOS = {
    "no_ball": VIDEO_DIR / "ad955df52afbae109714f1c7b532a1fc.mp4",
    "product": VIDEO_DIR / "aed1d653118d31929656516913c6f538.mp4",
    "large": VIDEO_DIR / "916413bfd632f7dbaf1206af6a0bc064.mp4",
}


def read_frames(path: Path) -> list[np.ndarray]:
    cap = cv2.VideoCapture(str(path))
    frames = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frames.append(frame)
    cap.release()
    return frames


def predict(model: YOLO, frames: list[np.ndarray]):
    output = []
    for start in range(0, len(frames), 32):
        batch = frames[start:start + 32]
        results = model.predict(
            batch, imgsz=320, conf=0.08, iou=0.50, max_det=100,
            batch=len(batch), device=0, half=True, verbose=False,
        )
        for result, frame in zip(results, batch):
            boxes = result.boxes.xyxy.cpu().numpy()
            scores = result.boxes.conf.cpu().numpy()
            widths = boxes[:, 2] - boxes[:, 0] if len(boxes) else np.empty(0)
            heights = boxes[:, 3] - boxes[:, 1] if len(boxes) else np.empty(0)
            aspect = widths / np.maximum(heights, 1e-9)
            side_ratio = np.maximum(widths, heights) / max(frame.shape[:2])
            keep = ((aspect >= 0.60) & (aspect <= 1.67) &
                    (side_ratio >= 0.006) & (side_ratio <= 0.60))
            output.append((boxes[keep], scores[keep]))
    return output


def match_index(reference: np.ndarray, boxes: np.ndarray) -> int | None:
    if reference is None or len(boxes) == 0:
        return None
    rcx, rcy = (reference[0] + reference[2]) * 0.5, (reference[1] + reference[3]) * 0.5
    rside = max(reference[2] - reference[0], reference[3] - reference[1])
    cx = (boxes[:, 0] + boxes[:, 2]) * 0.5
    cy = (boxes[:, 1] + boxes[:, 3]) * 0.5
    side = np.maximum(boxes[:, 2] - boxes[:, 0], boxes[:, 3] - boxes[:, 1])
    distance = np.hypot(cx - rcx, cy - rcy)
    scale_ratio = np.maximum(side, rside) / np.maximum(np.minimum(side, rside), 1e-6)
    cost = distance / np.maximum(side, rside) + 0.25 * np.abs(np.log(scale_ratio))
    valid = (distance <= np.maximum(side, rside) * 0.90 + 6) & (scale_ratio <= 2.4)
    if not np.any(valid):
        return None
    cost[~valid] = 1e9
    return int(np.argmin(cost))


def simulate(items, acquire: float, hold: float, confirm: int, max_misses: int) -> dict:
    active = False
    track_box = None
    pending_box = None
    pending_count = 0
    misses = 0
    output_frames = acquisitions = 0
    for boxes, scores in items:
        eligible = scores >= hold
        boxes, scores = boxes[eligible], scores[eligible]
        if active:
            matched = match_index(track_box, boxes)
            if matched is not None:
                track_box = boxes[matched]
                misses = 0
            else:
                misses += 1
                if misses > max_misses:
                    active = False
                    track_box = None
                    pending_box = None
                    pending_count = 0
            if active:
                output_frames += 1
                continue

        strong = scores >= acquire
        strong_boxes, strong_scores = boxes[strong], scores[strong]
        if len(strong_boxes) == 0:
            pending_box = None
            pending_count = 0
            continue
        if pending_box is None:
            best = int(np.argmax(strong_scores))
            pending_box = strong_boxes[best]
            pending_count = 1
        else:
            matched = match_index(pending_box, strong_boxes)
            if matched is None:
                best = int(np.argmax(strong_scores))
                pending_box = strong_boxes[best]
                pending_count = 1
            else:
                pending_box = strong_boxes[matched]
                pending_count += 1
        if pending_count >= confirm:
            active = True
            track_box = pending_box
            pending_box = None
            pending_count = 0
            misses = 0
            acquisitions += 1
            output_frames += 1
    return {
        "output_frame_rate": round(output_frames / max(1, len(items)), 4),
        "acquisitions": acquisitions,
    }


def main() -> None:
    model = YOLO(str(MODEL))
    predictions = {
        name: predict(model, read_frames(path))
        for name, path in VIDEOS.items()
    }
    rows = []
    for acquire, hold, confirm, max_misses in product(
        (0.28, 0.30, 0.32, 0.34, 0.36),
        (0.12, 0.15, 0.18, 0.20),
        (2, 3),
        (1, 2, 3),
    ):
        if hold >= acquire:
            continue
        rates = {
            name: simulate(items, acquire, hold, confirm, max_misses)
            for name, items in predictions.items()
        }
        score = (rates["large"]["output_frame_rate"]
                 + 0.35 * rates["product"]["output_frame_rate"]
                 - 1.8 * rates["no_ball"]["output_frame_rate"])
        rows.append({
            "acquire": acquire,
            "hold": hold,
            "confirm": confirm,
            "max_misses": max_misses,
            "score": round(score, 4),
            **rates,
        })
    rows.sort(key=lambda row: row["score"], reverse=True)
    output = PROJECT / "tests" / "v10_tracker_sweep.json"
    output.write_text(json.dumps(rows, indent=2), encoding="utf-8")
    print(json.dumps(rows[:20], indent=2))
    print(output)


if __name__ == "__main__":
    main()
