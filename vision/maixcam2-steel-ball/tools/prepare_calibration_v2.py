"""Select a balanced 64-frame INT8 calibration set from V2."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]


def minimum_input_diameter(label_path: Path) -> float | None:
    sizes = []
    for line in label_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        p = line.split()
        sizes.append((float(p[3]) * 320 + float(p[4]) * 240) * 0.5)
    return min(sizes) if sizes else None


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", type=Path,
                        default=PROJECT / "datasets" / "steel_ball_synth_v2")
    parser.add_argument("--output", type=Path,
                        default=PROJECT / "convert_maixcam2" / "datasets" / "train_images")
    args = parser.parse_args()
    labels = sorted((args.dataset / "labels" / "train").glob("*.txt"))
    groups = {"tiny": [], "medium": [], "large": [], "negative": []}
    for label in labels:
        size = minimum_input_diameter(label)
        if size is None:
            groups["negative"].append(label)
        elif size < 8:
            groups["tiny"].append(label)
        elif size < 16:
            groups["medium"].append(label)
        else:
            groups["large"].append(label)

    quotas = {"tiny": 28, "medium": 14, "large": 10, "negative": 12}
    selected = []
    for key, quota in quotas.items():
        items = groups[key]
        if len(items) < quota:
            raise RuntimeError(f"not enough {key} samples: {len(items)}")
        indexes = np.linspace(0, len(items) - 1, quota, dtype=int)
        selected.extend((key, items[int(i)]) for i in indexes)

    args.output.mkdir(parents=True, exist_ok=True)
    manifest = []
    for index, (group, label) in enumerate(selected):
        source = args.dataset / "images" / "train" / f"{label.stem}.jpg"
        image = cv2.imread(str(source), cv2.IMREAD_COLOR)
        if image is None:
            raise RuntimeError(f"cannot read {source}")
        stem = f"train_{index:05d}"
        jpg_path = args.output / f"{stem}.jpg"
        npy_path = args.output / f"{stem}.npy"
        cv2.imwrite(str(jpg_path), image, [cv2.IMWRITE_JPEG_QUALITY, 95])
        np.save(str(npy_path), image)
        manifest.append(f"{stem} {group} {source.name}")
    (args.output / "manifest.txt").write_text(chr(10).join(manifest), encoding="utf-8")
    print({key: quotas[key] for key in quotas})
    print(args.output)


if __name__ == "__main__":
    main()
