"""Run the exact no-hold control tracker on recovered Maix preview sequences."""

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


VIDEO_DIR = Path(
    "D:/电脑管家迁移文件/xwechat_files/wxid_y47m47ptx9d822_adf8/"
    "msg/video/2026-07"
)
VIDEOS = {
    "no_ball": VIDEO_DIR / "ad955df52afbae109714f1c7b532a1fc.mp4",
    "product": VIDEO_DIR / "aed1d653118d31929656516913c6f538.mp4",
    "large": VIDEO_DIR / "916413bfd632f7dbaf1206af6a0bc064.mp4",
    "new_1": VIDEO_DIR / "2903b8aff0c778beaebffde1060e1bc5.mp4",
    "new_2": VIDEO_DIR / "a27a7a904da98919114633a741422548.mp4",
}
MODELS = {
    "v12": PROJECT / "runs" / "steel_ball_user_v12" / "weights" / "best.pt",
    **{
        f"v14_epoch{index + 1}": (
            PROJECT / "runs" / "steel_ball_user_v14" /
            "weights" / f"epoch{index}.pt"
        )
        for index in range(4)
    },
}


def recover_sequence(path: Path) -> list[np.ndarray | None]:
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise FileNotFoundError(path)
    sequence = []
    previous = None
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        quad = detect_preview_quad(frame, previous)
        if quad is None:
            sequence.append(None)
            continue
        previous = quad
        sequence.append(warp_preview(frame, quad))
    cap.release()
    return sequence


def predict(
    model: YOLO,
    sequence: list[np.ndarray | None],
) -> list[tuple[np.ndarray, np.ndarray]]:
    output = [
        (np.empty((0, 4), dtype=np.float32), np.empty(0, dtype=np.float32))
        for _ in sequence
    ]
    indices = [index for index, frame in enumerate(sequence) if frame is not None]
    for start in range(0, len(indices), 48):
        batch_indices = indices[start:start + 48]
        batch = [sequence[index] for index in batch_indices]
        results = model.predict(
            batch, imgsz=(256, 320), conf=0.05, iou=0.50,
            max_det=100, batch=len(batch), device=0, half=True, verbose=False,
        )
        for index, result in zip(batch_indices, results):
            boxes = result.boxes.xyxy.cpu().numpy()
            scores = result.boxes.conf.cpu().numpy()
            if len(boxes):
                widths = boxes[:, 2] - boxes[:, 0]
                heights = boxes[:, 3] - boxes[:, 1]
                aspect = widths / np.maximum(heights, 1e-9)
                side_ratio = np.maximum(widths, heights) / 320.0
                area_ratio = widths * heights / (320.0 * 256.0)
                keep = (
                    (aspect >= 0.62) & (aspect <= 1.62)
                    & (side_ratio >= 0.012) & (side_ratio <= 0.90)
                    & (area_ratio <= 0.72)
                )
                boxes, scores = boxes[keep], scores[keep]
            output[index] = (boxes, scores)
    return output


def match(reference: np.ndarray, boxes: np.ndarray) -> int | None:
    if reference is None or not len(boxes):
        return None
    rcx = float((reference[0] + reference[2]) * 0.5)
    rcy = float((reference[1] + reference[3]) * 0.5)
    rside = float(max(reference[2] - reference[0], reference[3] - reference[1]))
    cx = (boxes[:, 0] + boxes[:, 2]) * 0.5
    cy = (boxes[:, 1] + boxes[:, 3]) * 0.5
    side = np.maximum(boxes[:, 2] - boxes[:, 0], boxes[:, 3] - boxes[:, 1])
    distance = np.hypot(cx - rcx, cy - rcy)
    scale = np.maximum(side, rside) / np.maximum(np.minimum(side, rside), 1e-6)
    valid = (distance <= 0.65 * np.maximum(side, rside) + 5) & (scale <= 1.75)
    if not np.any(valid):
        return None
    cost = distance / np.maximum(side, rside) + 0.35 * np.abs(np.log(scale))
    cost[~valid] = 1e9
    return int(np.argmin(cost))


def simulate(
    items: list[tuple[np.ndarray, np.ndarray]],
    confidence: float,
    confirmation: int,
) -> dict:
    pending = None
    pending_hits = 0
    locked = None
    outputs = acquisitions = raw_frames = 0
    for boxes, scores in items:
        keep = scores >= confidence
        boxes, scores = boxes[keep], scores[keep]
        raw_frames += int(len(boxes) > 0)
        if locked is not None:
            index = match(locked, boxes)
            if index is not None:
                locked = boxes[index]
                outputs += 1
                continue
            locked = None
            pending = None
            pending_hits = 0
        if not len(boxes):
            pending = None
            pending_hits = 0
            continue
        if pending is None:
            index = int(np.argmax(scores))
            pending = boxes[index]
            pending_hits = 1
        else:
            index = match(pending, boxes)
            if index is None:
                index = int(np.argmax(scores))
                pending_hits = 1
            else:
                pending_hits += 1
            pending = boxes[index]
        if pending_hits >= confirmation:
            locked = pending
            pending = None
            pending_hits = 0
            outputs += 1
            acquisitions += 1
    return {
        "frames": len(items),
        "raw_frame_rate": round(raw_frames / max(1, len(items)), 5),
        "control_frame_rate": round(outputs / max(1, len(items)), 5),
        "acquisitions": acquisitions,
    }


def main() -> None:
    sequences = {name: recover_sequence(path) for name, path in VIDEOS.items()}
    report = {}
    for model_name, path in MODELS.items():
        print(f"evaluate {model_name}", flush=True)
        model = YOLO(str(path))
        predicted = {
            name: predict(model, sequence)
            for name, sequence in sequences.items()
        }
        report[model_name] = {
            "path": str(path),
            "settings": {
                f"c{confidence:.2f}_n{confirmation}": {
                    name: simulate(items, confidence, confirmation)
                    for name, items in predicted.items()
                }
                for confidence in (
                    0.35, 0.40, 0.45, 0.50, 0.55, 0.60, 0.65
                )
                for confirmation in (2, 3, 4)
            },
        }
        del model
    output = PROJECT / "tests" / "maix_control_tracker_sweep.json"
    output.write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(f"saved={output}")


if __name__ == "__main__":
    main()
