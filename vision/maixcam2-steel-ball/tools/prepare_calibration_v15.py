"""Create a balanced 640x480 INT8 calibration set for V15."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
DATA = PROJECT / "datasets" / "user_steelball_v15_competition"


def read_count(path: Path):
    lines = [line for line in path.read_text(
        encoding="utf-8").splitlines() if line.strip()]
    sides = []
    for line in lines:
        _, _, _, width, height = map(float, line.split())
        sides.append(min(width * 640, height * 480))
    return len(lines), min(sides, default=9999), max(sides, default=0)


def evenly(items, count):
    if len(items) < count:
        raise RuntimeError(f"need {count}, found {len(items)}")
    indices = np.linspace(0, len(items) - 1, count, dtype=int)
    return [items[int(i)] for i in indices]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output", type=Path,
        default=PROJECT / "convert_maixcam2_v15" / "datasets" / "train_images")
    args = parser.parse_args()
    records = []
    for label in sorted((DATA / "labels" / "train").glob("*.txt")):
        count, smallest, largest = read_count(label)
        image = DATA / "images" / "train" / f"{label.stem}.jpg"
        records.append((image, count, smallest, largest))
    groups = {
        "negative": evenly([r for r in records if r[1] == 0], 20),
        "small_ball": evenly([r for r in records
                              if 1 <= r[1] <= 80 and r[2] <= 14], 20),
        "large_ball": evenly([r for r in records
                              if 1 <= r[1] <= 30 and r[3] >= 80], 12),
        "mixed": evenly([r for r in records if 2 <= r[1] <= 120], 12),
    }
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = []
    index = 0
    for group, group_records in groups.items():
        for source, count, smallest, largest in group_records:
            image = cv2.imread(str(source))
            if image is None:
                raise ValueError(source)
            # Calibration tensors must exactly match the exported model input.
            scale = min(640 / image.shape[1], 480 / image.shape[0])
            resized = cv2.resize(
                image, (round(image.shape[1] * scale),
                        round(image.shape[0] * scale)),
                interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
            canvas = np.full((480, 640, 3), 114, np.uint8)
            x = (640 - resized.shape[1]) // 2
            y = (480 - resized.shape[0]) // 2
            canvas[y:y + resized.shape[0], x:x + resized.shape[1]] = resized
            stem = f"train_{index:05d}"
            cv2.imwrite(str(args.output / f"{stem}.jpg"), canvas,
                        [cv2.IMWRITE_JPEG_QUALITY, 95])
            np.save(str(args.output / f"{stem}.npy"), canvas)
            manifest.append(
                f"{stem} {group} objects={count} min={smallest:.1f} "
                f"max={largest:.1f} {source.name}")
            index += 1
    (args.output / "manifest.txt").write_text(
        "\n".join(manifest), encoding="utf-8")
    print({key: len(value) for key, value in groups.items()})
    print(args.output)


if __name__ == "__main__":
    main()
