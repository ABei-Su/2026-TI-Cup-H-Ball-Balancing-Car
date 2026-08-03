"""Stage-3 tiny steel-ball fine-tuning without increasing deploy cost."""

from __future__ import annotations

import argparse
import os
from pathlib import Path

import torch


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--model",
        default=str(PROJECT / "runs" / "steel_ball_yolo11n_v2" /
                    "weights" / "best.pt"),
    )
    parser.add_argument("--epochs", type=int, default=55)
    parser.add_argument("--batch", type=int, default=64)
    parser.add_argument("--workers", type=int, default=0)
    parser.add_argument("--name", default="steel_ball_yolo11n_v3")
    args = parser.parse_args()

    model = YOLO(args.model)
    model.train(
        data=str(PROJECT / "configs" / "steel_ball_v2.yaml"),
        epochs=args.epochs,
        imgsz=320,
        batch=args.batch,
        device="0" if torch.cuda.is_available() else "cpu",
        workers=args.workers,
        project=str(PROJECT / "runs"),
        name=args.name,
        exist_ok=True,
        pretrained=True,
        cache=False,
        optimizer="AdamW",
        patience=28,
        close_mosaic=15,
        cos_lr=True,
        amp=True,
        seed=20260724,
        deterministic=True,
        lr0=0.0012,
        lrf=0.04,
        momentum=0.90,
        weight_decay=0.0007,
        warmup_epochs=2.0,
        box=9.0,
        cls=0.35,
        dfl=1.7,
        degrees=10.0,
        translate=0.13,
        scale=0.42,
        shear=2.0,
        perspective=0.0005,
        fliplr=0.5,
        flipud=0.12,
        hsv_h=0.010,
        hsv_s=0.20,
        hsv_v=0.30,
        mosaic=0.48,
        mixup=0.0,
        erasing=0.18,
        plots=True,
    )


if __name__ == "__main__":
    main()
