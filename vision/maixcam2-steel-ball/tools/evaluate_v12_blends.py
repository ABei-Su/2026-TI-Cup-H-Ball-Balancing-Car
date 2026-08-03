"""Fast threshold sweep for V11/V12 blended checkpoints on user videos."""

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
MODEL_DIR = PROJECT / "runs" / "steel_ball_v12_blends"


def read_frames(path: Path) -> list[np.ndarray]:
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise FileNotFoundError(path)
    frames = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frames.append(frame)
    cap.release()
    return frames


def predictions(model: YOLO, frames: list[np.ndarray]) -> list[np.ndarray]:
    output = []
    for start in range(0, len(frames), 32):
        batch = frames[start:start + 32]
        results = model.predict(
            batch, imgsz=(256, 320), conf=0.05, iou=0.50,
            max_det=300, batch=len(batch), device=0, half=True, verbose=False,
        )
        for result, frame in zip(results, batch):
            boxes = result.boxes.xyxy.cpu().numpy()
            scores = result.boxes.conf.cpu().numpy()
            if len(boxes):
                height, width = frame.shape[:2]
                box_w = boxes[:, 2] - boxes[:, 0]
                box_h = boxes[:, 3] - boxes[:, 1]
                aspect = box_w / np.maximum(box_h, 1e-9)
                side_ratio = np.maximum(box_w, box_h) / max(width, height)
                area_ratio = box_w * box_h / max(1, width * height)
                keep = (
                    (aspect >= 0.62) & (aspect <= 1.62)
                    & (side_ratio >= 0.006) & (side_ratio <= 0.90)
                    & (area_ratio <= 0.72)
                )
                scores = scores[keep]
            output.append(scores)
    return output


def rates(items: list[np.ndarray], confidence: float) -> dict:
    active = [bool(np.any(scores >= confidence)) for scores in items]
    confirmed_outputs = {2: 0, 3: 0, 4: 0}
    streak = 0
    for value in active:
        streak = streak + 1 if value else 0
        for confirmation in confirmed_outputs:
            confirmed_outputs[confirmation] += int(streak >= confirmation)
    return {
        "raw": round(sum(active) / max(1, len(active)), 5),
        **{
            f"confirm{confirmation}_upper_bound": round(
                outputs / max(1, len(active)), 5
            )
            for confirmation, outputs in confirmed_outputs.items()
        },
    }


def main() -> None:
    frames = {name: read_frames(path) for name, path in VIDEOS.items()}
    report = {}
    models = {
        "v11": PROJECT / "runs" / "steel_ball_user_v11" / "weights" / "epoch2.pt",
        "v12": PROJECT / "runs" / "steel_ball_user_v12" / "weights" / "best.pt",
        **{
            f"v13_epoch{index + 1}": (
                PROJECT / "runs" / "steel_ball_user_v13" /
                "weights" / f"epoch{index}.pt"
            )
            for index in range(4)
        },
        **{path.stem: path for path in sorted(MODEL_DIR.glob("*.pt"))},
    }
    for model_name, path in models.items():
        print(f"evaluate {model_name}", flush=True)
        model = YOLO(str(path))
        predicted = {
            name: predictions(model, video_frames)
            for name, video_frames in frames.items()
        }
        report[model_name] = {
            "path": str(path),
            "thresholds": {
                f"{confidence:.2f}": {
                    name: rates(items, confidence)
                    for name, items in predicted.items()
                }
                for confidence in (
                    0.20, 0.25, 0.30, 0.35, 0.40,
                    0.45, 0.50, 0.55, 0.60, 0.65,
                )
            },
        }
        del model

    rows = []
    for model_name, values in report.items():
        for confidence, video_rates in values["thresholds"].items():
            false_control = video_rates["no_ball"]["confirm4_upper_bound"]
            positive = (
                0.70 * video_rates["large"]["confirm4_upper_bound"]
                + 0.25 * video_rates["product"]["confirm4_upper_bound"]
                + 0.05 * video_rates["new_2"]["confirm4_upper_bound"]
            )
            rows.append({
                "model": model_name,
                "path": values["path"],
                "confidence": float(confidence),
                "score": round(
                    positive - 1.0 * (false_control > 0)
                    - 5.0 * false_control,
                    6,
                ),
                **video_rates,
            })
    rows.sort(
        key=lambda row: (
            row["no_ball"]["confirm4_upper_bound"] == 0,
            row["score"],
            row["large"]["confirm4_upper_bound"],
        ),
        reverse=True,
    )
    output = PROJECT / "tests" / "v12_blend_video_sweep.json"
    output.write_text(
        json.dumps({"ranked": rows, "models": report}, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(json.dumps(rows[:20], ensure_ascii=True, indent=2))
    print(f"saved={output}")


if __name__ == "__main__":
    main()
