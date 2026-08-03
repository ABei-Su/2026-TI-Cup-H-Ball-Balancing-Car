"""Fine-tune V4 with matched real positives and hard negatives."""

from __future__ import annotations

import os
from pathlib import Path


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def main() -> None:
    weights = PROJECT / "runs" / "steel_ball_yolo11n_v4" / "weights" / "best.pt"
    YOLO(str(weights)).train(
        data=str(PROJECT / "configs" / "steel_ball_v6.yaml"),
        epochs=10,
        imgsz=640,
        rect=True,
        batch=20,
        device=0,
        workers=0,
        project=str(PROJECT / "runs"),
        name="steel_ball_yolo11n_v6",
        exist_ok=True,
        optimizer="AdamW",
        lr0=0.00005,
        lrf=0.15,
        momentum=0.90,
        weight_decay=0.0008,
        warmup_epochs=0.0,
        warmup_bias_lr=0.0,
        warmup_momentum=0.90,
        cos_lr=True,
        patience=6,
        box=9.5,
        cls=0.36,
        dfl=1.8,
        hsv_h=0.006,
        hsv_s=0.10,
        hsv_v=0.18,
        degrees=3.0,
        translate=0.04,
        scale=0.15,
        shear=0.6,
        perspective=0.0001,
        flipud=0.02,
        fliplr=0.5,
        mosaic=0.05,
        mixup=0.0,
        erasing=0.03,
        freeze=10,
        cache=False,
        amp=True,
        seed=20250803,
        plots=True,
        verbose=True,
    )


if __name__ == "__main__":
    main()
