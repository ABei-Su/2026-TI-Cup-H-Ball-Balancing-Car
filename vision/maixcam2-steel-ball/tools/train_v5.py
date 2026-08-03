"""Fine-tune V4 against real UI/device hard negatives."""

from __future__ import annotations

import argparse
import os
from pathlib import Path


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--weights",
        type=Path,
        default=PROJECT / "runs" / "steel_ball_yolo11n_v4" /
        "weights" / "best.pt",
    )
    parser.add_argument("--epochs", type=int, default=8)
    parser.add_argument("--batch", type=int, default=20)
    args = parser.parse_args()
    YOLO(str(args.weights)).train(
        data=str(PROJECT / "configs" / "steel_ball_v5_balanced.yaml"),
        epochs=args.epochs,
        imgsz=640,
        rect=True,
        batch=args.batch,
        device=0,
        workers=0,
        project=str(PROJECT / "runs"),
        name="steel_ball_yolo11n_v5_balanced",
        exist_ok=True,
        optimizer="AdamW",
        lr0=0.00002,
        lrf=0.20,
        momentum=0.90,
        weight_decay=0.0008,
        warmup_epochs=0.0,
        warmup_bias_lr=0.0,
        warmup_momentum=0.90,
        cos_lr=True,
        patience=8,
        box=9.5,
        cls=0.32,
        dfl=1.8,
        hsv_h=0.006,
        hsv_s=0.10,
        hsv_v=0.18,
        degrees=4.0,
        translate=0.05,
        scale=0.18,
        shear=0.8,
        perspective=0.0002,
        flipud=0.04,
        fliplr=0.5,
        mosaic=0.08,
        mixup=0.0,
        erasing=0.04,
        freeze=10,
        cache=False,
        amp=True,
        seed=20260725,
        plots=True,
        verbose=True,
    )


if __name__ == "__main__":
    main()
