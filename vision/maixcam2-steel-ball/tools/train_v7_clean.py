"""Train V7 from generic YOLO11n weights using the audited clean dataset."""

from __future__ import annotations

import os
from pathlib import Path


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def main() -> None:
    YOLO(str(PROJECT / "yolo11n.pt")).train(
        data=str(PROJECT / "configs" / "steel_ball_v7.yaml"),
        epochs=16,
        imgsz=640,
        rect=True,
        batch=20,
        device=0,
        workers=0,
        project=str(PROJECT / "runs"),
        name="steel_ball_yolo11n_v7_clean",
        exist_ok=True,
        optimizer="AdamW",
        lr0=0.0007,
        lrf=0.08,
        momentum=0.90,
        weight_decay=0.0007,
        warmup_epochs=1.0,
        warmup_bias_lr=0.02,
        cos_lr=True,
        patience=6,
        box=8.5,
        cls=0.70,
        dfl=1.6,
        hsv_h=0.006,
        hsv_s=0.12,
        hsv_v=0.20,
        degrees=3.0,
        translate=0.04,
        scale=0.15,
        shear=0.4,
        perspective=0.0001,
        flipud=0.02,
        fliplr=0.5,
        mosaic=0.05,
        mixup=0.0,
        erasing=0.02,
        freeze=0,
        cache=False,
        amp=True,
        seed=20260726,
        plots=True,
        save_period=1,
        verbose=True,
    )


if __name__ == "__main__":
    main()
