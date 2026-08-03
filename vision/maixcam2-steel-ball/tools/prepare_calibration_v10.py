"""Create a 64-image INT8 calibration set matched to the V10 deployment domain."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
DATASET = PROJECT / "datasets" / "user_steelball_v10"


def select(pattern: str, quota: int) -> list[Path]:
    items = sorted((DATASET / "images" / "train").glob(pattern))
    if len(items) < quota:
        raise RuntimeError(f"not enough {pattern}: {len(items)} < {quota}")
    indexes = np.linspace(0, len(items) - 1, quota, dtype=int)
    return [items[int(index)] for index in indexes]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output", type=Path,
        default=PROJECT / "convert_maixcam2_v10" / "datasets" / "train_images",
    )
    args = parser.parse_args()
    groups = {
        "focus": select("focus_*", 16),
        "web": select("pseudo_web_*", 16),
        "real_video": select("pseudo_product_*", 8) + select("pseudo_large_*", 8),
        "negative": select("raw_hardneg_*", 16),
    }
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = []
    index = 0
    for group, paths in groups.items():
        for source in paths:
            image = cv2.imdecode(np.fromfile(str(source), dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise RuntimeError(f"cannot read {source}")
            stem = f"train_{index:05d}"
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if not ok:
                raise RuntimeError(f"cannot encode {source}")
            encoded.tofile(str(args.output / f"{stem}.jpg"))
            np.save(str(args.output / f"{stem}.npy"), image)
            manifest.append(f"{stem} {group} {source.name}")
            index += 1
    (args.output / "manifest.txt").write_text("\n".join(manifest), encoding="utf-8")
    print({name: len(paths) for name, paths in groups.items()})
    print(args.output)


if __name__ == "__main__":
    main()
