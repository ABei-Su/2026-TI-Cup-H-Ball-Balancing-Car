"""Bootstrap YOLO labels for real images; every label must be manually reviewed."""

from __future__ import annotations

import argparse
import os
from pathlib import Path

import cv2

PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("--weights", type=Path, default=PROJECT / "artifacts" / "target_yolo11n_320x256_best.pt")
    parser.add_argument("--split", choices=("train", "val"), default="train")
    parser.add_argument("--conf", type=float, default=0.25)
    args = parser.parse_args()
    output = PROJECT / "datasets" / "target_real"
    image_dir = output / "images" / args.split
    label_dir = output / "labels" / args.split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    files = sorted(p for p in args.source.iterdir() if p.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp"})
    model = YOLO(str(args.weights))
    results = model.predict([str(p) for p in files], imgsz=(256, 320), conf=args.conf, iou=0.45, verbose=False)
    for source, result in zip(files, results):
        frame = cv2.imread(str(source))
        if frame is None:
            continue
        h, w = frame.shape[:2]
        dest = image_dir / (source.stem + ".jpg")
        cv2.imwrite(str(dest), frame, [cv2.IMWRITE_JPEG_QUALITY, 94])
        lines = []
        if len(result.boxes):
            # Competition scenes should contain at most one target; keep the best.
            idx = int(result.boxes.conf.argmax())
            x1, y1, x2, y2 = result.boxes.xyxy[idx].cpu().numpy()
            lines.append(f"0 {(x1+x2)/(2*w):.6f} {(y1+y2)/(2*h):.6f} {(x2-x1)/w:.6f} {(y2-y1)/h:.6f}")
        (label_dir / (source.stem + ".txt")).write_text("\n".join(lines), encoding="utf-8")
    print(f"Wrote {len(files)} images to {image_dir}")
    print("IMPORTANT: manually correct missed targets, false positives, and loose boxes before training.")


if __name__ == "__main__":
    main()
