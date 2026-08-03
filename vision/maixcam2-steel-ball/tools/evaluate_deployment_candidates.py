"""Compare deployment sizes and hard-negative false positives."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def evaluate(model_path: Path) -> dict:
    model = YOLO(str(model_path))
    product = PROJECT / "tests" / "user_product_reference.png"
    negative_dir = PROJECT / "datasets" / "steel_ball_synth_v5" / "images" / "val"
    negatives = sorted(negative_dir.glob("hardneg_*.jpg"))
    sizes = {
        "320x256": (256, 320),
        "480x384": (384, 480),
        "640x512": (512, 640),
    }
    report = {}
    for name, shape in sizes.items():
        report[name] = {}
        for conf in (0.15, 0.20, 0.25, 0.30):
            product_result = model.predict(
                str(product), imgsz=shape, conf=conf, iou=0.65,
                max_det=200, verbose=False, device="cpu",
            )[0]
            negative_results = model.predict(
                [str(path) for path in negatives],
                imgsz=shape, conf=conf, iou=0.65,
                max_det=50, batch=32, verbose=False, device="cpu",
            )
            counts = [len(result.boxes) for result in negative_results]
            report[name][f"{conf:.2f}"] = {
                "product_detections": len(product_result.boxes),
                "negative_images_with_fp": sum(count > 0 for count in counts),
                "negative_total_fp": sum(counts),
                "negative_images": len(counts),
            }
    return report


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--name", required=True)
    args = parser.parse_args()
    report = evaluate(args.model)
    output = PROJECT / "tests" / f"{args.name}_deployment_candidates.json"
    output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    print(f"saved={output}")


if __name__ == "__main__":
    main()
