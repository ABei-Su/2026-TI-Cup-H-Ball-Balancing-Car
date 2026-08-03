"""Train the lightweight steel-ball detector for MaixCAM2."""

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
    parser.add_argument("--model", default=str(PROJECT / "yolo11n.pt"))
    parser.add_argument("--data", default=str(PROJECT / "configs" / "steel_ball.yaml"))
    parser.add_argument("--epochs", type=int, default=55)
    parser.add_argument("--batch", type=int, default=64)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--name", default="steel_ball_yolo11n")
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()
    model = YOLO(args.model)
    model.train(
        data=args.data,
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
        patience=12,
        close_mosaic=8,
        cos_lr=True,
        amp=True,
        seed=20260722,
        deterministic=True,
        degrees=12.0,
        translate=0.16,
        scale=0.52,
        shear=4.0,
        perspective=0.0008,
        fliplr=0.5,
        flipud=0.20,
        hsv_h=0.012,
        hsv_s=0.22,
        hsv_v=0.34,
        mosaic=0.75,
        mixup=0.08,
        copy_paste=0.0,
        plots=True,
        resume=args.resume,
    )


if __name__ == "__main__":
    main()
