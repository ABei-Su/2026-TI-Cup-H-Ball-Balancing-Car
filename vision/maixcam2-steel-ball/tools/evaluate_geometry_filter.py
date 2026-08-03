"""Quantify cheap on-device geometry filters for V4 detections."""

from __future__ import annotations

import json
import os
from pathlib import Path


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def accepted(box, ratio_limit: float, max_side: float) -> bool:
    x1, y1, x2, y2 = map(float, box.xyxy[0])
    w, h = x2 - x1, y2 - y1
    ratio = w / max(1.0, h)
    return (
        w >= 3 and h >= 3
        and 1.0 / ratio_limit <= ratio <= ratio_limit
        and max(w, h) <= max_side
    )


def main() -> None:
    model = YOLO(str(
        PROJECT / "runs" / "steel_ball_yolo11n_v4" / "weights" / "best.pt"
    ))
    product = PROJECT / "tests" / "user_product_reference.png"
    negatives = sorted(
        (PROJECT / "datasets" / "steel_ball_synth_v5" /
         "images" / "val").glob("hardneg_*.jpg")
    )
    report = {}
    for conf in (0.20, 0.25, 0.30):
        product_result = model.predict(
            str(product), imgsz=(256, 320), conf=conf, iou=0.65,
            max_det=200, verbose=False, device="cpu",
        )[0]
        negative_results = model.predict(
            [str(p) for p in negatives], imgsz=(256, 320),
            conf=conf, iou=0.65, max_det=50, batch=32,
            verbose=False, device="cpu",
        )
        report[f"{conf:.2f}"] = {}
        for ratio in (1.25, 1.40, 1.60):
            for max_side in (64, 96, 128):
                key = f"ratio{ratio:.2f}_max{max_side}"
                product_count = sum(
                    accepted(box, ratio, max_side) for box in product_result.boxes
                )
                counts = [
                    sum(accepted(box, ratio, max_side) for box in result.boxes)
                    for result in negative_results
                ]
                report[f"{conf:.2f}"][key] = {
                    "product": product_count,
                    "neg_images_fp": sum(count > 0 for count in counts),
                    "neg_total_fp": sum(counts),
                }
    output = PROJECT / "tests" / "geometry_filter_sweep.json"
    output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
