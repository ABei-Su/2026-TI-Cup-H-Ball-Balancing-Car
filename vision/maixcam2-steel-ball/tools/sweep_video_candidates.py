"""Sweep training epochs, confidence and cheap geometry filters on user videos."""

from __future__ import annotations

import json
import os
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


VIDEO1 = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07\ad955df52afbae109714f1c7b532a1fc.mp4")
VIDEO3 = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07\916413bfd632f7dbaf1206af6a0bc064.mp4")

MODELS = {
    "supplied": Path(r"training\钢球\steelball_yolo11n_640_best.pt"),
    "v8_best": PROJECT / "runs" / "steel_ball_user_v8" / "weights" / "best.pt",
    "v9_epoch01": PROJECT / "runs" / "steel_ball_user_v9" / "weights" / "epoch0.pt",
    "v9_epoch06": PROJECT / "runs" / "steel_ball_user_v9" / "weights" / "epoch5.pt",
    "v9_epoch12": PROJECT / "runs" / "steel_ball_user_v9" / "weights" / "epoch11.pt",
    "v9_epoch14": PROJECT / "runs" / "steel_ball_user_v9" / "weights" / "epoch13.pt",
    "v9_epoch17": PROJECT / "runs" / "steel_ball_user_v9" / "weights" / "epoch16.pt",
    "v9_epoch19": PROJECT / "runs" / "steel_ball_user_v9" / "weights" / "epoch18.pt",
    "v9_last": PROJECT / "runs" / "steel_ball_user_v9" / "weights" / "last.pt",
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
    for start in range(0, len(frames), 24):
        results = model.predict(frames[start:start + 24], imgsz=320, conf=0.10,
                                iou=0.50, max_det=300, batch=24, device=0,
                                verbose=False)
        for result in results:
            boxes = result.boxes.xyxy.cpu().numpy()
            conf = result.boxes.conf.cpu().numpy()
            output.append((boxes, conf))
    return output


def rate(items, threshold: float, geometry: bool) -> dict:
    frame_hits = detections = 0
    for boxes, scores in items:
        keep = scores >= threshold
        if geometry and len(boxes):
            widths = boxes[:, 2] - boxes[:, 0]
            heights = boxes[:, 3] - boxes[:, 1]
            aspect = widths / np.maximum(1e-9, heights)
            sides = np.maximum(widths, heights)
            keep &= (aspect >= 0.55) & (aspect <= 1.82)
            keep &= (sides >= 8.0) & (sides <= 400.0)
        count = int(np.count_nonzero(keep))
        frame_hits += int(count > 0)
        detections += count
    return {
        "frame_rate": round(frame_hits / max(1, len(items)), 4),
        "detections_per_frame": round(detections / max(1, len(items)), 4),
    }


def main() -> None:
    frames1, frames3 = read_frames(VIDEO1), read_frames(VIDEO3)
    report = {}
    for name, path in MODELS.items():
        if not path.exists():
            continue
        print(f"evaluate {name}")
        model = YOLO(str(path))
        p1, p3 = predictions(model, frames1), predictions(model, frames3)
        model_report = {}
        for conf in (0.15, 0.20, 0.25, 0.30, 0.35, 0.40):
            for geometry in (False, True):
                key = f"c{conf:.2f}_{'geo' if geometry else 'raw'}"
                no_ball = rate(p1, conf, geometry)
                large = rate(p3, conf, geometry)
                model_report[key] = {
                    "no_ball": no_ball,
                    "large_video": large,
                    "score": round(
                        large["frame_rate"] - 1.5 * no_ball["frame_rate"], 4),
                }
        report[name] = model_report
        del model
    output = PROJECT / "tests" / "video_candidate_sweep.json"
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    compact = {}
    for name, values in report.items():
        compact[name] = sorted(
            ({"setting": key, **value} for key, value in values.items()),
            key=lambda value: value["score"], reverse=True)[:5]
    print(json.dumps(compact, ensure_ascii=True, indent=2))
    print(f"saved={output}")


if __name__ == "__main__":
    main()
