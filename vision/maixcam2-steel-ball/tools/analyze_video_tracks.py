"""Analyse low-confidence detections and temporal support on the three user videos."""

from __future__ import annotations

import json
import os
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


MODEL = Path(r"training\钢球\steelball_yolo11n_640_best.pt")
VIDEO_DIR = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07"
)
VIDEOS = {
    "video1_no_ball_lab": VIDEO_DIR / "ad955df52afbae109714f1c7b532a1fc.mp4",
    "video2_product_page": VIDEO_DIR / "aed1d653118d31929656516913c6f538.mp4",
    "video3_large_balls": VIDEO_DIR / "916413bfd632f7dbaf1206af6a0bc064.mp4",
}


def geometry(box: np.ndarray, width: int, height: int) -> bool:
    x1, y1, x2, y2 = map(float, box)
    bw, bh = x2 - x1, y2 - y1
    aspect = bw / max(bh, 1e-6)
    side = max(bw, bh)
    return 0.62 <= aspect <= 1.62 and 6 <= side <= 0.90 * max(width, height)


def center_support(box: np.ndarray, candidates: np.ndarray) -> bool:
    if len(candidates) == 0:
        return False
    cx = (box[0] + box[2]) * 0.5
    cy = (box[1] + box[3]) * 0.5
    side = max(box[2] - box[0], box[3] - box[1])
    ccx = (candidates[:, 0] + candidates[:, 2]) * 0.5
    ccy = (candidates[:, 1] + candidates[:, 3]) * 0.5
    cside = np.maximum(candidates[:, 2] - candidates[:, 0],
                       candidates[:, 3] - candidates[:, 1])
    distance = np.hypot(ccx - cx, ccy - cy)
    scale_ratio = np.maximum(cside, side) / np.maximum(np.minimum(cside, side), 1e-6)
    return bool(np.any((distance <= np.maximum(side, cside) * 0.75 + 5) &
                       (scale_ratio <= 1.9)))


def analyse(model: YOLO, path: Path) -> dict:
    cap = cv2.VideoCapture(str(path))
    frames = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frames.append(frame)
    cap.release()

    detections: list[tuple[np.ndarray, np.ndarray]] = []
    for start in range(0, len(frames), 32):
        results = model.predict(
            frames[start:start + 32], imgsz=320, conf=0.01, iou=0.55,
            max_det=100, batch=min(32, len(frames) - start), device=0,
            half=True, verbose=False,
        )
        for result, frame in zip(results, frames[start:start + 32]):
            boxes = result.boxes.xyxy.cpu().numpy()
            confs = result.boxes.conf.cpu().numpy()
            keep = np.array([geometry(box, frame.shape[1], frame.shape[0])
                             for box in boxes], dtype=bool)
            detections.append((boxes[keep], confs[keep]))

    supported = []
    for index, (boxes, confs) in enumerate(detections):
        previous = detections[index - 1][0] if index else np.empty((0, 4))
        following = detections[index + 1][0] if index + 1 < len(detections) else np.empty((0, 4))
        for box, confidence in zip(boxes, confs):
            if center_support(box, previous) or center_support(box, following):
                supported.append((box, float(confidence)))

    all_boxes = [box for boxes, _ in detections for box in boxes]
    all_conf = [float(c) for _, confs in detections for c in confs]
    support_conf = [confidence for _, confidence in supported]
    support_boxes = [box for box, _ in supported]

    def summary(boxes: list[np.ndarray], confs: list[float]) -> dict:
        sides = [float(max(b[2] - b[0], b[3] - b[1])) for b in boxes]
        aspects = [float((b[2] - b[0]) / max(1e-6, b[3] - b[1])) for b in boxes]
        return {
            "count": len(boxes),
            "boxes_per_frame": round(len(boxes) / max(1, len(frames)), 4),
            "confidence_p50_p75_p90_max": [
                round(float(np.percentile(confs, q)), 4) if confs else 0
                for q in (50, 75, 90, 100)
            ],
            "side_p10_p50_p90": [
                round(float(np.percentile(sides, q)), 2) if sides else 0
                for q in (10, 50, 90)
            ],
            "aspect_p10_p50_p90": [
                round(float(np.percentile(aspects, q)), 3) if aspects else 0
                for q in (10, 50, 90)
            ],
        }

    return {
        "frames": len(frames),
        "all_geometry_candidates": summary(all_boxes, all_conf),
        "temporally_supported": summary(support_boxes, support_conf),
        "supported_fraction": round(len(supported) / max(1, len(all_boxes)), 4),
    }


def main() -> None:
    model = YOLO(str(MODEL))
    report = {name: analyse(model, path) for name, path in VIDEOS.items()}
    output = PROJECT / "tests" / "video_low_conf_track_analysis.json"
    output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
