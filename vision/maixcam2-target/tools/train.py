from __future__ import annotations

import argparse
import os
from pathlib import Path

import torch

PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def main() -> None:
    project = PROJECT
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default="yolo11n.pt")
    parser.add_argument("--data", type=Path, default=project / "configs" / "target.yaml")
    parser.add_argument("--name", default="target_yolo11n")
    parser.add_argument("--epochs", type=int, default=60)
    parser.add_argument("--batch", type=int, default=32)
    parser.add_argument("--device", default="0" if torch.cuda.is_available() else "cpu")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()

    dataset = args.data
    if not (project / "datasets" / "target_synth" / "images" / "train").exists():
        raise SystemExit("Dataset missing; run tools/generate_synthetic.py first")
    model = YOLO(args.model)
    model.train(
        data=str(dataset),
        epochs=args.epochs,
        imgsz=320,
        batch=args.batch,
        device=args.device,
        workers=args.workers,
        project=str(project / "runs"),
        name=args.name,
        exist_ok=True,
        pretrained=True,
        cache="disk",
        patience=15,
        close_mosaic=10,
        cos_lr=True,
        amp=True,
        seed=2025,
        deterministic=True,
        degrees=8.0,
        translate=0.15,
        scale=0.45,
        shear=3.0,
        perspective=0.0005,
        fliplr=0.5,
        flipud=0.15,
        hsv_h=0.015,
        hsv_s=0.35,
        hsv_v=0.3,
        plots=True,
        resume=args.resume,
    )


if __name__ == "__main__":
    main()
