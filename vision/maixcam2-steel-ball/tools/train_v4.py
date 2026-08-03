"""Fine-tune the dense-target V4 detector at 640-pixel training scale."""

from __future__ import annotations

import argparse
import os
from pathlib import Path


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", type=Path,
                        default=PROJECT / "runs" / "steel_ball_yolo11n_v3" /
                        "weights" / "best.pt")
    parser.add_argument("--epochs", type=int, default=42)
    parser.add_argument("--batch", type=int, default=20)
    parser.add_argument("--workers", type=int, default=0)
    args = parser.parse_args()
    YOLO(str(args.weights)).train(
        data=str(PROJECT / "configs" / "steel_ball_v4.yaml"),
        epochs=args.epochs,
        imgsz=640,
        rect=True,
        batch=args.batch,
        device=0,
        workers=args.workers,
        project=str(PROJECT / "runs"),
        name="steel_ball_yolo11n_v4",
        exist_ok=True,
        optimizer="AdamW",
        lr0=0.0008,
        lrf=0.05,
        momentum=0.90,
        weight_decay=0.0007,
        warmup_epochs=2.0,
        cos_lr=True,
        patience=18,
        close_mosaic=10,
        box=9.5,
        cls=0.32,
        dfl=1.8,
        hsv_h=0.008,
        hsv_s=0.16,
        hsv_v=0.24,
        degrees=7.0,
        translate=0.08,
        scale=0.30,
        shear=1.5,
        perspective=0.0003,
        flipud=0.08,
        fliplr=0.5,
        mosaic=0.22,
        mixup=0.0,
        erasing=0.12,
        cache=False,
        amp=True,
        seed=20260724,
        plots=True,
        verbose=True,
    )


if __name__ == "__main__":
    main()
