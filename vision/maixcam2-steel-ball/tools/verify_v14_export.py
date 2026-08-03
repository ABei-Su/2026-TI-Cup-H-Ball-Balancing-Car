"""Compare the selected V14 PyTorch and exported ONNX models."""

from __future__ import annotations

import json
import os
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


PT = PROJECT / "runs" / "steel_ball_user_v14" / "weights" / "epoch0.pt"
ONNX = PROJECT / "artifacts" / "steel_ball_user_v14_epoch0_320x256.onnx"
FRAMES = PROJECT / "tests" / "maix_screen_frames"
SETS = ("no_ball", "large", "new_1", "new_2")
CONFIDENCE = 0.50
MAX_PER_SET = 30


def sampled_images(name: str) -> list[Path]:
    paths = sorted((FRAMES / name).glob("*.jpg"))
    if len(paths) <= MAX_PER_SET:
        return paths
    indices = np.linspace(0, len(paths) - 1, MAX_PER_SET, dtype=int)
    return [paths[index] for index in indices]


def filtered(result) -> tuple[np.ndarray, np.ndarray]:
    boxes = result.boxes.xyxy.cpu().numpy()
    scores = result.boxes.conf.cpu().numpy()
    if not len(boxes):
        return boxes, scores
    widths = boxes[:, 2] - boxes[:, 0]
    heights = boxes[:, 3] - boxes[:, 1]
    aspect = widths / np.maximum(heights, 1e-9)
    keep = (
        (widths >= 4) & (heights >= 4)
        & (aspect >= 1.0 / 1.62) & (aspect <= 1.62)
        & (np.maximum(widths, heights) <= 0.90 * 320)
        & (widths * heights <= 0.72 * 320 * 256)
    )
    return boxes[keep], scores[keep]


def predict(model: YOLO, path: Path):
    frame = cv2.imread(str(path))
    result = model.predict(
        frame, imgsz=(256, 320), conf=0.05, iou=0.50,
        max_det=100, device="cpu", verbose=False,
    )[0]
    return filtered(result)


def main() -> None:
    models = {"pt": YOLO(str(PT)), "onnx": YOLO(str(ONNX), task="detect")}
    report = {"confidence": CONFIDENCE, "sets": {}}
    for set_name in SETS:
        paths = sampled_images(set_name)
        summaries = {
            name: {"active": 0, "detections": 0, "scores": []}
            for name in models
        }
        agreement = 0
        for path in paths:
            active = {}
            for model_name, model in models.items():
                _, scores = predict(model, path)
                selected = scores[scores >= CONFIDENCE]
                active[model_name] = bool(len(selected))
                summaries[model_name]["active"] += int(active[model_name])
                summaries[model_name]["detections"] += int(len(selected))
                summaries[model_name]["scores"].extend(selected.tolist())
            agreement += int(active["pt"] == active["onnx"])
        report["sets"][set_name] = {
            "frames": len(paths),
            "active_agreement": agreement / max(1, len(paths)),
            **{
                model_name: {
                    "active_frames": values["active"],
                    "detections": values["detections"],
                    "mean_score": (
                        float(np.mean(values["scores"]))
                        if values["scores"] else None
                    ),
                }
                for model_name, values in summaries.items()
            },
        }
        print(set_name, report["sets"][set_name], flush=True)
    output = PROJECT / "tests" / "v14_export_parity.json"
    output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"saved={output}")


if __name__ == "__main__":
    main()
