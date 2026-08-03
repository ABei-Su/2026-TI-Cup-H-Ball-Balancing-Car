"""Audit V15 labels and render density-stratified contact sheets."""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
DATA = PROJECT / "datasets" / "user_steelball_v15"
OUT = PROJECT / "tests" / "v15_prepared_audit"


def label_boxes(label: Path, width: int, height: int):
    boxes = []
    for line in label.read_text(encoding="utf-8").splitlines():
        fields = line.split()
        if len(fields) != 5:
            continue
        _, xc, yc, bw, bh = map(float, fields)
        boxes.append(((xc - bw / 2) * width, (yc - bh / 2) * height,
                      (xc + bw / 2) * width, (yc + bh / 2) * height))
    return np.asarray(boxes, np.float32).reshape(-1, 4)


def render(path: Path, boxes: np.ndarray, count: int):
    image = cv2.imread(str(path))
    if image is None:
        raise ValueError(path)
    for x1, y1, x2, y2 in boxes:
        cv2.rectangle(image, (round(x1), round(y1)),
                      (round(x2), round(y2)), (0, 0, 255), 1)
    cv2.putText(image, f"{path.stem} n={count}", (4, 18),
                cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 255, 255), 1,
                cv2.LINE_AA)
    return cv2.resize(image, (256, 256), interpolation=cv2.INTER_AREA)


def contact(items, columns=5):
    rows = (len(items) + columns - 1) // columns
    canvas = np.full((rows * 256, columns * 256, 3), 28, np.uint8)
    for i, item in enumerate(items):
        y, x = divmod(i, columns)
        canvas[y * 256:(y + 1) * 256, x * 256:(x + 1) * 256] = item
    return canvas


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    report = {}
    for split in ("train", "val"):
        records = []
        aspects, sides, counts = [], [], []
        for image_path in sorted((DATA / "images" / split).glob("*.jpg")):
            label = DATA / "labels" / split / f"{image_path.stem}.txt"
            image = cv2.imread(str(image_path))
            if image is None:
                continue
            boxes = label_boxes(label, image.shape[1], image.shape[0])
            if len(boxes):
                wh = boxes[:, 2:] - boxes[:, :2]
                aspects.extend((wh[:, 0] / np.maximum(wh[:, 1], 1e-9)).tolist())
                sides.extend(np.minimum(wh[:, 0], wh[:, 1]).tolist())
            counts.append(len(boxes))
            if "_full" in image_path.stem:
                records.append((len(boxes), image_path, boxes))
        records.sort(key=lambda item: item[0])
        if records:
            positions = np.unique(np.linspace(0, len(records) - 1, 30, dtype=int))
            chosen = [records[i] for i in positions]
            rendered = [render(path, boxes, count)
                        for count, path, boxes in chosen]
            cv2.imwrite(str(OUT / f"{split}_density_review.jpg"),
                        contact(rendered), [cv2.IMWRITE_JPEG_QUALITY, 92])
        report[split] = {
            "images": len(counts),
            "positive_images": sum(count > 0 for count in counts),
            "negative_images": sum(count == 0 for count in counts),
            "instances": int(sum(counts)),
            "instances_per_image_percentiles": {
                str(p): float(np.percentile(counts, p))
                for p in (0, 25, 50, 75, 90, 95, 99, 100)},
            "aspect_percentiles": {
                str(p): float(np.percentile(aspects, p))
                for p in (0, 1, 5, 50, 95, 99, 100)},
            "min_side_px_percentiles": {
                str(p): float(np.percentile(sides, p))
                for p in (0, 1, 5, 50, 95, 99, 100)},
        }
    destination = OUT / "report.json"
    destination.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    print(destination)


if __name__ == "__main__":
    main()
