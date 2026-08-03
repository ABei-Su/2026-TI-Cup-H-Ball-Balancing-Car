"""Select V10 checkpoint and threshold using all three user videos."""

from __future__ import annotations

import json
import os
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


VIDEO_DIR = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07"
)
VIDEOS = {
    "no_ball": VIDEO_DIR / "ad955df52afbae109714f1c7b532a1fc.mp4",
    "product": VIDEO_DIR / "aed1d653118d31929656516913c6f538.mp4",
    "large": VIDEO_DIR / "916413bfd632f7dbaf1206af6a0bc064.mp4",
}
WEIGHTS = PROJECT / "runs" / "steel_ball_user_v10" / "weights"
MODELS = {
    "supplied": Path(r"training\钢球\steelball_yolo11n_640_best.pt"),
    **{f"v10_epoch{epoch + 1:02d}": WEIGHTS / f"epoch{epoch}.pt" for epoch in range(10)},
}


def read_frames(path: Path, stride: int = 3) -> list[np.ndarray]:
    cap = cv2.VideoCapture(str(path))
    frames = []
    index = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if index % stride == 0:
            frames.append(frame)
        index += 1
    cap.release()
    return frames


def predictions(model: YOLO, frames: list[np.ndarray]):
    output = []
    for start in range(0, len(frames), 32):
        batch = frames[start:start + 32]
        results = model.predict(
            batch, imgsz=320, conf=0.08, iou=0.50, max_det=300,
            batch=len(batch), device=0, half=True, verbose=False,
        )
        for result, frame in zip(results, batch):
            output.append((
                result.boxes.xyxy.cpu().numpy(),
                result.boxes.conf.cpu().numpy(),
                frame.shape[:2],
            ))
    return output


def rate(items, threshold: float, geometry: bool) -> dict:
    frame_hits = detections = 0
    for boxes, scores, (height, width) in items:
        keep = scores >= threshold
        if geometry and len(boxes):
            widths = boxes[:, 2] - boxes[:, 0]
            heights = boxes[:, 3] - boxes[:, 1]
            aspect = widths / np.maximum(1e-9, heights)
            side_ratio = np.maximum(widths, heights) / max(width, height)
            keep &= (aspect >= 0.60) & (aspect <= 1.67)
            keep &= (side_ratio >= 0.006) & (side_ratio <= 0.60)
        count = int(np.count_nonzero(keep))
        frame_hits += int(count > 0)
        detections += count
    return {
        "frame_rate": round(frame_hits / max(1, len(items)), 4),
        "detections_per_frame": round(detections / max(1, len(items)), 4),
    }


def main() -> None:
    frames = {name: read_frames(path) for name, path in VIDEOS.items()}
    report = {}
    for model_name, path in MODELS.items():
        print(f"evaluate {model_name}", flush=True)
        model = YOLO(str(path))
        predicted = {name: predictions(model, values) for name, values in frames.items()}
        settings = {}
        for conf in (0.12, 0.15, 0.18, 0.20, 0.24, 0.28, 0.32, 0.36, 0.40):
            for geometry in (False, True):
                key = f"c{conf:.2f}_{'geo' if geometry else 'raw'}"
                rates = {name: rate(items, conf, geometry)
                         for name, items in predicted.items()}
                rates["score"] = round(
                    rates["large"]["frame_rate"]
                    + 0.35 * rates["product"]["frame_rate"]
                    - 1.5 * rates["no_ball"]["frame_rate"],
                    4,
                )
                settings[key] = rates
        report[model_name] = settings
        del model

    output = PROJECT / "tests" / "v10_epoch_video_sweep.json"
    output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    compact = {
        name: sorted(
            ({"setting": key, **value} for key, value in values.items()),
            key=lambda value: value["score"], reverse=True,
        )[:4]
        for name, values in report.items()
    }
    print(json.dumps(compact, indent=2))
    print(output)


if __name__ == "__main__":
    main()
