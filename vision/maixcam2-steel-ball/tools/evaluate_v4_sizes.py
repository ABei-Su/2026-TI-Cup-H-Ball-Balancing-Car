"""Measure V4 detections on the user's product screenshot at deployable sizes."""

from __future__ import annotations

import json
import os
from pathlib import Path

import cv2


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def main() -> None:
    weights = PROJECT / "runs" / "steel_ball_yolo11n_v4" / "weights" / "best.pt"
    source = PROJECT / "tests" / "user_product_reference.png"
    output_dir = PROJECT / "tests" / "v4_size_sweep"
    output_dir.mkdir(parents=True, exist_ok=True)
    model = YOLO(str(weights))
    report = {}

    for size in (384, 480, 640):
        report[str(size)] = {}
        for conf in (0.10, 0.15, 0.20, 0.25):
            result = model.predict(
                str(source),
                imgsz=size,
                conf=conf,
                iou=0.65,
                max_det=150,
                verbose=False,
                device="cpu",
            )[0]
            report[str(size)][f"{conf:.2f}"] = len(result.boxes)
            if conf == 0.15:
                cv2.imwrite(
                    str(output_dir / f"product_{size}_conf015.jpg"),
                    result.plot(labels=False, conf=False, line_width=2),
                )

    output = PROJECT / "tests" / "v4_size_sweep.json"
    output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
