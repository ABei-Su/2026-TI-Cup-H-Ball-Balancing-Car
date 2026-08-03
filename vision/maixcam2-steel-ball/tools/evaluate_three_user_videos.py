"""Measure detection count, false-positive rate and speed on three user videos."""

from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


VIDEOS = {
    "video1_no_ball_lab": Path(
        r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
        r"\msg\video\2026-07\ad955df52afbae109714f1c7b532a1fc.mp4"
    ),
    "video2_product_page": Path(
        r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
        r"\msg\video\2026-07\aed1d653118d31929656516913c6f538.mp4"
    ),
    "video3_large_balls": Path(
        r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
        r"\msg\video\2026-07\916413bfd632f7dbaf1206af6a0bc064.mp4"
    ),
}


def evaluate(model: YOLO, path: Path, imgsz: int, conf: float) -> dict:
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise FileNotFoundError(path)
    total = frames_with = detections = 0
    confidences: list[float] = []
    max_sides: list[float] = []
    batches: list[np.ndarray] = []
    started = time.perf_counter()

    def consume(frames: list[np.ndarray]) -> None:
        nonlocal total, frames_with, detections
        results = model.predict(frames, imgsz=imgsz, conf=conf, iou=0.50,
                                max_det=300, batch=len(frames), device=0,
                                verbose=False)
        for result in results:
            count = len(result.boxes)
            total += 1
            frames_with += int(count > 0)
            detections += count
            if count:
                confidences.extend(result.boxes.conf.cpu().numpy().tolist())
                boxes = result.boxes.xyxy.cpu().numpy()
                max_sides.extend(np.maximum(boxes[:, 2] - boxes[:, 0],
                                            boxes[:, 3] - boxes[:, 1]).tolist())

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        batches.append(frame)
        if len(batches) == 24:
            consume(batches)
            batches = []
    if batches:
        consume(batches)
    cap.release()
    elapsed = time.perf_counter() - started
    return {
        "frames": total,
        "frames_with_detection": frames_with,
        "frame_detection_rate": round(frames_with / max(1, total), 5),
        "detections": detections,
        "detections_per_frame": round(detections / max(1, total), 4),
        "confidence": {
            "mean": round(float(np.mean(confidences)), 5) if confidences else 0,
            "p95": round(float(np.percentile(confidences, 95)), 5) if confidences else 0,
            "max": round(float(max(confidences)), 5) if confidences else 0,
        },
        "max_side_pixels": {
            "median": round(float(np.median(max_sides)), 3) if max_sides else 0,
            "p95": round(float(np.percentile(max_sides, 95)), 3) if max_sides else 0,
            "max": round(float(max(max_sides)), 3) if max_sides else 0,
        },
        "elapsed_seconds": round(elapsed, 3),
        "pc_pipeline_fps": round(total / max(1e-9, elapsed), 2),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--name", required=True)
    parser.add_argument("--imgsz", type=int, default=320)
    parser.add_argument("--conf", type=float, default=0.20)
    parser.add_argument("--output", type=Path,
                        default=PROJECT / "tests" / "three_video_metrics.json")
    args = parser.parse_args()
    model = YOLO(str(args.model))
    report = {
        "name": args.name,
        "model": str(args.model),
        "imgsz": args.imgsz,
        "conf": args.conf,
        "videos": {
            name: evaluate(model, path, args.imgsz, args.conf)
            for name, path in VIDEOS.items()
        },
    }
    existing = {}
    if args.output.exists():
        existing = json.loads(args.output.read_text(encoding="utf-8"))
    existing[args.name] = report
    args.output.write_text(json.dumps(existing, ensure_ascii=False, indent=2),
                           encoding="utf-8")
    print(json.dumps(report, ensure_ascii=True, indent=2))
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
