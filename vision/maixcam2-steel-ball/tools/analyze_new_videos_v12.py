"""Analyze the two July-24 user videos with the current and supplied models.

The videos are recordings of the deployed preview, so the report deliberately
calls detections "responses" rather than ground-truth true/false positives.
"""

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
    "new_video_1": Path(
        "D:/电脑管家迁移文件/xwechat_files/wxid_y47m47ptx9d822_adf8/"
        "msg/video/2026-07/2903b8aff0c778beaebffde1060e1bc5.mp4"
    ),
    "new_video_2": Path(
        "D:/电脑管家迁移文件/xwechat_files/wxid_y47m47ptx9d822_adf8/"
        "msg/video/2026-07/a27a7a904da98919114633a741422548.mp4"
    ),
}


def blur_score(frame: np.ndarray) -> float:
    """Resolution-normalized Laplacian variance; larger means sharper."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.resize(gray, (360, 640), interpolation=cv2.INTER_AREA)
    return float(cv2.Laplacian(gray, cv2.CV_32F).var())


def response_summary(frame_records: list[dict], threshold: float) -> dict:
    active = [record["top_conf"] >= threshold for record in frame_records]
    runs: list[int] = []
    current = 0
    for value in active:
        if value:
            current += 1
        elif current:
            runs.append(current)
            current = 0
    if current:
        runs.append(current)
    confirmed = 0
    streak = 0
    for value in active:
        streak = streak + 1 if value else 0
        confirmed += int(streak >= 4)
    return {
        "threshold": threshold,
        "response_frames": int(sum(active)),
        "response_rate": round(float(np.mean(active)), 5),
        "four_frame_control_rate": round(confirmed / max(1, len(active)), 5),
        "longest_run_frames": max(runs, default=0),
        "runs_at_least_4": sum(run >= 4 for run in runs),
    }


def analyze_model(model: YOLO, frames: list[np.ndarray]) -> dict:
    records: list[dict] = []
    started = time.perf_counter()
    for start in range(0, len(frames), 24):
        batch = frames[start:start + 24]
        results = model.predict(
            batch,
            imgsz=(256, 320),
            conf=0.05,
            iou=0.50,
            max_det=100,
            batch=len(batch),
            device=0,
            half=True,
            verbose=False,
        )
        for result in results:
            if len(result.boxes):
                scores = result.boxes.conf.cpu().numpy()
                boxes = result.boxes.xyxy.cpu().numpy()
                sides = np.maximum(boxes[:, 2] - boxes[:, 0],
                                   boxes[:, 3] - boxes[:, 1])
                top = int(np.argmax(scores))
                records.append({
                    "count_005": int(len(scores)),
                    "top_conf": float(scores[top]),
                    "top_side": float(sides[top]),
                    "largest_side": float(sides.max()),
                })
            else:
                records.append({
                    "count_005": 0,
                    "top_conf": 0.0,
                    "top_side": 0.0,
                    "largest_side": 0.0,
                })
    elapsed = time.perf_counter() - started
    largest = [record["largest_side"] for record in records
               if record["largest_side"] > 0]
    return {
        "pipeline_fps": round(len(frames) / max(elapsed, 1e-9), 2),
        "threshold_sweep": [
            response_summary(records, threshold)
            for threshold in (0.12, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70)
        ],
        "largest_response_side_px": {
            "median": round(float(np.median(largest)), 2) if largest else 0.0,
            "p95": round(float(np.percentile(largest, 95)), 2) if largest else 0.0,
            "max": round(float(max(largest)), 2) if largest else 0.0,
        },
    }


def read_video(path: Path) -> tuple[list[np.ndarray], dict]:
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise FileNotFoundError(path)
    fps = float(cap.get(cv2.CAP_PROP_FPS))
    frames: list[np.ndarray] = []
    blur: list[float] = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frames.append(frame)
        blur.append(blur_score(frame))
    cap.release()
    height, width = frames[0].shape[:2]
    return frames, {
        "frames": len(frames),
        "fps": round(fps, 3),
        "width": width,
        "height": height,
        "blur_laplacian_360x640": {
            "median": round(float(np.median(blur)), 2),
            "p10": round(float(np.percentile(blur, 10)), 2),
            "p90": round(float(np.percentile(blur, 90)), 2),
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--current",
        type=Path,
        default=PROJECT / "runs" / "steel_ball_user_v11" / "weights" / "epoch2.pt",
    )
    parser.add_argument(
        "--supplied",
        type=Path,
        default=Path("E:/ee/training/钢球/steelball_yolo11n_640_best.pt"),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=PROJECT / "tests" / "new_videos_v12_baseline.json",
    )
    args = parser.parse_args()

    models = {
        "v11_current": YOLO(str(args.current)),
        "user_supplied": YOLO(str(args.supplied)),
    }
    report: dict = {"models": {}, "videos": {}}
    cached: dict[str, list[np.ndarray]] = {}
    for name, path in VIDEOS.items():
        frames, metadata = read_video(path)
        cached[name] = frames
        report["videos"][name] = {"path": str(path), **metadata}
    for model_name, model in models.items():
        report["models"][model_name] = {}
        for video_name, frames in cached.items():
            report["models"][model_name][video_name] = analyze_model(model, frames)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(report, ensure_ascii=True, indent=2))
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
