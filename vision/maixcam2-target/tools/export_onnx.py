from __future__ import annotations

import argparse
import os
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def main() -> None:
    project = PROJECT
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", type=Path, default=project / "runs" / "target_yolo11n" / "weights" / "best.pt")
    parser.add_argument("--width", type=int, default=320)
    # YOLO's maximum stride is 32, so both dimensions must be divisible by 32.
    parser.add_argument("--height", type=int, default=256)
    args = parser.parse_args()
    if not args.weights.exists():
        raise SystemExit(f"Weights not found: {args.weights}")
    model = YOLO(str(args.weights))
    path = model.export(
        format="onnx",
        imgsz=[args.height, args.width],
        dynamic=False,
        simplify=True,
        opset=17,
    )
    print(path)


if __name__ == "__main__":
    main()
