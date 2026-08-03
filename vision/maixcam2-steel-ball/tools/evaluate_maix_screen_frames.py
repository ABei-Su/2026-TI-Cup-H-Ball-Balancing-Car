"""Evaluate models on recovered 320x256 MaixCAM preview frames."""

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


def read_frames(name: str) -> list[np.ndarray]:
    images = []
    for path in sorted((FRAMES / name).glob("*.jpg")):
        image = cv2.imread(str(path))
        if image is not None:
            images.append(image)
    return images


def predict(model: YOLO, frames: list[np.ndarray]) -> list[np.ndarray]:
    output = []
    for start in range(0, len(frames), 48):
        batch = frames[start:start + 48]
        results = model.predict(
            batch, imgsz=(256, 320), conf=0.05, iou=0.50,
            max_det=100, batch=len(batch), device=0, half=True, verbose=False,
        )
        for result in results:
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
                scores = scores[keep]
            output.append(scores)
    return output


def summarize(items: list[np.ndarray], confidence: float) -> dict:
    active = [bool(np.any(scores >= confidence)) for scores in items]
    counts = [int(np.count_nonzero(scores >= confidence)) for scores in items]
    return {
        "frames": len(items),
        "frame_rate": round(sum(active) / max(1, len(active)), 5),
        "detections_per_frame": round(sum(counts) / max(1, len(counts)), 5),
    }


def main() -> None:
    frames = {
        name: read_frames(name)
        for name in ("no_ball", "product", "large", "new_1", "new_2")
    }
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
        **{
            f"v14_epoch{index + 1}": (
                PROJECT / "runs" / "steel_ball_user_v14" /
                "weights" / f"epoch{index}.pt"
            )
            for index in range(4)
        },
        **{
            path.stem: path
            for path in sorted(
                (PROJECT / "runs" / "steel_ball_v12_blends").glob("*.pt")
            )
        },
    }
    report = {}
    for model_name, path in models.items():
        print(f"evaluate {model_name}", flush=True)
        model = YOLO(str(path))
        predicted = {
            name: predict(model, video_frames)
            for name, video_frames in frames.items()
        }
        report[model_name] = {
            "path": str(path),
            "thresholds": {
                f"{confidence:.2f}": {
                    name: summarize(items, confidence)
                    for name, items in predicted.items()
                }
                for confidence in (
                    0.15, 0.20, 0.25, 0.30, 0.35,
                    0.40, 0.45, 0.50, 0.55, 0.60,
                )
            },
        }
        del model
    output = PROJECT / "tests" / "maix_screen_model_sweep.json"
    output.write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(f"saved={output}")


if __name__ == "__main__":
    main()
