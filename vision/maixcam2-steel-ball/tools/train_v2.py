"""Fine-tune V1 on the harder tiny-target V2 dataset."""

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
    parser.add_argument("--model", default=str(
        PROJECT / "artifacts" / "steel_ball_yolo11n_best.pt"))
    parser.add_argument("--epochs", type=int, default=65)
    parser.add_argument("--batch", type=int, default=64)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--name", default="steel_ball_yolo11n_v2")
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
        cache="disk",
        patience=16,
        close_mosaic=10,
        cos_lr=True,
        amp=True,
        seed=20260723,
        deterministic=True,
        lr0=0.004,
        lrf=0.025,
        weight_decay=0.0006,
        degrees=15.0,
        translate=0.19,
        scale=0.60,
        shear=5.0,
        perspective=0.0012,
        fliplr=0.5,
        flipud=0.22,
        hsv_h=0.015,
        hsv_s=0.28,
        hsv_v=0.40,
        mosaic=0.82,
        mixup=0.10,
        plots=True,
    )


if __name__ == "__main__":
    main()
