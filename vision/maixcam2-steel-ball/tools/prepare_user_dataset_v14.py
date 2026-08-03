"""Replace mismatched phone-frame negatives with recovered Maix preview negatives."""

from __future__ import annotations

import json
import os
import shutil
from collections import Counter
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


SOURCE = PROJECT / "datasets" / "user_steelball_v12"
PREVIEWS = PROJECT / "tests" / "maix_screen_frames"
OUTPUT = PROJECT / "datasets" / "user_steelball_v14"
MINER = PROJECT / "runs" / "steel_ball_user_v11" / "weights" / "epoch2.pt"


def link_or_copy(source: Path, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(source, destination)
    except OSError:
        shutil.copy2(source, destination)


def copy_positive_samples(report: Counter) -> None:
    for split in ("train", "val"):
        labels = SOURCE / "labels" / split
        for label in labels.glob("*.txt"):
            if label.stat().st_size == 0:
                continue
            image = SOURCE / "images" / split / f"{label.stem}.jpg"
            if not image.exists():
                continue
            link_or_copy(image, OUTPUT / "images" / split / image.name)
            link_or_copy(label, OUTPUT / "labels" / split / label.name)
            report[f"{split}_positive_images"] += 1


def remove_display_overlay(image: np.ndarray) -> np.ndarray:
    """Remove V4 green/yellow/red debug marks from the phone-recorded LCD."""
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    green = cv2.inRange(hsv, np.array((34, 75, 70)), np.array((100, 255, 255)))
    yellow = cv2.inRange(hsv, np.array((12, 100, 100)), np.array((38, 255, 255)))
    red1 = cv2.inRange(hsv, np.array((0, 130, 110)), np.array((8, 255, 255)))
    red2 = cv2.inRange(hsv, np.array((172, 130, 110)), np.array((179, 255, 255)))
    mask = cv2.bitwise_or(green, yellow)
    mask = cv2.bitwise_or(mask, red1)
    mask = cv2.bitwise_or(mask, red2)
    mask = cv2.dilate(mask, np.ones((3, 3), np.uint8), iterations=1)
    return cv2.inpaint(image, mask, 3, cv2.INPAINT_TELEA)


def encode_negative(image: np.ndarray, split: str, stem: str) -> None:
    image_dir = OUTPUT / "images" / split
    label_dir = OUTPUT / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(
        str(image_dir / f"{stem}.jpg"),
        image,
        [cv2.IMWRITE_JPEG_QUALITY, 95],
    )
    (label_dir / f"{stem}.txt").write_text("", encoding="utf-8")


def context_crop(image: np.ndarray, box: np.ndarray, expansion: float) -> np.ndarray:
    height, width = image.shape[:2]
    x1, y1, x2, y2 = map(float, box)
    cx, cy = (x1 + x2) * 0.5, (y1 + y2) * 0.5
    side = max(28.0, max(x2 - x1, y2 - y1) * expansion)
    side = min(side, float(min(width, height)))
    xa = int(np.clip(round(cx - side * 0.5), 0, width - side))
    ya = int(np.clip(round(cy - side * 0.5), 0, height - side))
    xb, yb = int(round(xa + side)), int(round(ya + side))
    return image[ya:yb, xa:xb]


def perceptual_hash(image: np.ndarray) -> np.ndarray:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    small = cv2.resize(gray, (16, 16), interpolation=cv2.INTER_AREA)
    coefficients = cv2.dct(np.float32(small))[:8, :8]
    threshold = float(np.median(coefficients.reshape(-1)[1:]))
    return (coefficients > threshold).reshape(-1)


def prepare_negatives(report: Counter) -> None:
    records: list[tuple[str, str, np.ndarray]] = []
    for source_name in ("no_ball", "new_2"):
        paths = sorted((PREVIEWS / source_name).glob("*.jpg"))
        cutoff = int(round(len(paths) * 0.72))
        for order, path in enumerate(paths):
            image = cv2.imread(str(path))
            if image is None:
                continue
            cleaned = remove_display_overlay(image)
            split = "train" if order < cutoff else "val"
            stem = f"lcdneg_{source_name}_{order:04d}"
            encode_negative(cleaned, split, stem)
            report[f"{split}_negative_full"] += 1
            if split == "train":
                records.append((source_name, stem, cleaned))

    # Mine precisely the regions that V11 confuses with steel balls. Every
    # source frame above is user-confirmed to contain no steel ball.
    model = YOLO(str(MINER))
    crop_hashes: list[np.ndarray] = []
    saved = 0
    images = [record[2] for record in records]
    for start in range(0, len(images), 48):
        batch = images[start:start + 48]
        results = model.predict(
            batch, imgsz=(256, 320), conf=0.08, iou=0.50,
            max_det=10, batch=len(batch), device=0, half=True, verbose=False,
        )
        for offset, (image, result) in enumerate(zip(batch, results)):
            source_name, stem, _ = records[start + offset]
            boxes = result.boxes.xyxy.cpu().numpy()
            scores = result.boxes.conf.cpu().numpy()
            for box_index in np.argsort(-scores)[:2]:
                for expansion in (1.6, 2.5):
                    crop = context_crop(image, boxes[box_index], expansion)
                    if min(crop.shape[:2]) < 24:
                        continue
                    value = perceptual_hash(crop)
                    if crop_hashes and min(
                        int(np.count_nonzero(value != old))
                        for old in crop_hashes
                    ) < 3:
                        continue
                    crop_hashes.append(value)
                    encode_negative(
                        crop, "train",
                        f"lcdhard_{source_name}_{saved:04d}",
                    )
                    saved += 1
    report["train_negative_hard_crops"] = saved


def main() -> None:
    if OUTPUT.exists():
        raise FileExistsError(f"refusing to overwrite {OUTPUT}")
    report: Counter = Counter()
    copy_positive_samples(report)
    prepare_negatives(report)
    result = dict(report)
    for split in ("train", "val"):
        result[f"{split}_total"] = len(list((OUTPUT / "images" / split).glob("*.jpg")))
    result["output"] = str(OUTPUT)
    path = PROJECT / "tests" / "user_dataset_v14_prepare.json"
    path.write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(result, ensure_ascii=True, indent=2))
    print(path)


if __name__ == "__main__":
    main()
