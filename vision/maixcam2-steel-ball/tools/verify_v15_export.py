"""Compare selected V15 PyTorch and fixed 640x480 ONNX outputs."""

from __future__ import annotations

import json
import os
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))
from ultralytics import YOLO

PT = PROJECT / "runs" / "steel_ball_user_v15_refine" / "weights" / "epoch2.pt"
ONNX = PROJECT / "artifacts" / "steel_ball_yolo11_v15_640x480.onnx"
FRAMES = PROJECT / "tests" / "maix_screen_frames"
SETS = ("no_ball", "product", "large", "new_2")
CONFIDENCE = 0.64
MAX_PER_SET = 40


def sampled(name):
    paths = sorted((FRAMES / name).glob("*.jpg"))
    if len(paths) <= MAX_PER_SET:
        return paths
    indices = np.linspace(0, len(paths) - 1, MAX_PER_SET, dtype=int)
    return [paths[int(index)] for index in indices]


def predict(model, path):
    image = cv2.imread(str(path))
    image = cv2.resize(image, (640, 480), interpolation=cv2.INTER_LINEAR)
    result = model.predict(
        image, imgsz=(480, 640), conf=0.05, iou=0.50,
        max_det=100, device="cpu", verbose=False)[0]
    boxes = result.boxes.xyxy.cpu().numpy()
    scores = result.boxes.conf.cpu().numpy()
    if not len(boxes):
        return boxes, scores
    wh = boxes[:, 2:] - boxes[:, :2]
    aspect = wh[:, 0] / np.maximum(wh[:, 1], 1e-9)
    keep = (
        (np.minimum(wh[:, 0], wh[:, 1]) >= 4) &
        (aspect >= 1 / 1.62) & (aspect <= 1.62) &
        (wh[:, 0] * wh[:, 1] <= 0.78 * image.shape[0] * image.shape[1])
    )
    return boxes[keep], scores[keep]


def main():
    models = {"pt": YOLO(str(PT)), "onnx": YOLO(str(ONNX), task="detect")}
    report = {"confidence": CONFIDENCE, "sets": {}}
    for set_name in SETS:
        rows = {name: {"active": 0, "detections": 0, "scores": []}
                for name in models}
        agreement = 0
        for path in sampled(set_name):
            active = {}
            for name, model in models.items():
                _, scores = predict(model, path)
                selected = scores[scores >= CONFIDENCE]
                active[name] = bool(len(selected))
                rows[name]["active"] += int(active[name])
                rows[name]["detections"] += len(selected)
                rows[name]["scores"].extend(selected.tolist())
            agreement += int(active["pt"] == active["onnx"])
        count = len(sampled(set_name))
        report["sets"][set_name] = {
            "frames": count,
            "active_agreement": agreement / max(1, count),
            **{name: {
                "active_frames": values["active"],
                "detections": values["detections"],
                "mean_score": (float(np.mean(values["scores"]))
                               if values["scores"] else None),
            } for name, values in rows.items()},
        }
        print(set_name, report["sets"][set_name])
    destination = PROJECT / "tests" / "v15_export_parity.json"
    destination.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(destination)


if __name__ == "__main__":
    main()
