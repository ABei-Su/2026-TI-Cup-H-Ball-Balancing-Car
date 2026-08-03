"""Audit the user-provided YOLO steel-ball datasets before training."""

from __future__ import annotations

import hashlib
import json
from collections import Counter
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(r"training\钢球\extracted")
DATASETS = {
    "web_mixed": ROOT / "web_996_mixed" / "xunlian300",
    "real_labeled": ROOT / "real_784_labeled" / "dataset",
}
IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".webp", ".bmp"}


def read_image(path: Path):
    """OpenCV's Windows build cannot decode non-ASCII paths directly."""
    try:
        return cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    except (OSError, ValueError):
        return None


def percentile(values: list[float]) -> dict[str, float]:
    if not values:
        return {}
    return {
        str(p): round(float(np.percentile(values, p)), 5)
        for p in (0, 1, 5, 25, 50, 75, 95, 99, 100)
    }


def audit_one(root: Path) -> tuple[dict, dict[str, str]]:
    images = sorted(p for p in (root / "images").iterdir()
                    if p.is_file() and p.suffix.lower() in IMAGE_EXTS)
    label_dir = root / "labels"
    instances: list[int] = []
    widths: list[float] = []
    heights: list[float] = []
    areas: list[float] = []
    aspects: list[float] = []
    pixel_sides: list[float] = []
    dims: Counter[str] = Counter()
    classes: Counter[int] = Counter()
    empty = missing = invalid = tiny = extreme_aspect = 0
    hashes: dict[str, str] = {}
    highest: list[tuple[int, str]] = []

    for image_path in images:
        hashes[image_path.name] = hashlib.sha1(image_path.read_bytes()).hexdigest()
        image = read_image(image_path)
        if image is None:
            dims["unreadable"] += 1
            iw = ih = 1
        else:
            ih, iw = image.shape[:2]
            dims[f"{iw}x{ih}"] += 1
        label_path = label_dir / f"{image_path.stem}.txt"
        if not label_path.exists():
            missing += 1
            instances.append(0)
            continue
        lines = [line.strip() for line in label_path.read_text(
            encoding="utf-8", errors="replace").splitlines() if line.strip()]
        if not lines:
            empty += 1
        valid_count = 0
        for line in lines:
            fields = line.split()
            if len(fields) != 5:
                invalid += 1
                continue
            try:
                cls = int(float(fields[0]))
                xc, yc, bw, bh = map(float, fields[1:])
            except ValueError:
                invalid += 1
                continue
            if not (0 <= xc <= 1 and 0 <= yc <= 1 and
                    0 < bw <= 1 and 0 < bh <= 1 and
                    0 <= xc - bw / 2 and xc + bw / 2 <= 1 and
                    0 <= yc - bh / 2 and yc + bh / 2 <= 1):
                invalid += 1
                continue
            valid_count += 1
            classes[cls] += 1
            widths.append(bw)
            heights.append(bh)
            areas.append(bw * bh)
            aspect = (bw * iw) / max(1e-9, bh * ih)
            aspects.append(aspect)
            side_px = min(bw * iw, bh * ih)
            pixel_sides.append(side_px)
            tiny += int(side_px < 3.0)
            extreme_aspect += int(aspect < 0.55 or aspect > 1.82)
        instances.append(valid_count)
        highest.append((valid_count, image_path.name))

    duplicate_groups = Counter(hashes.values())
    return ({
        "root": str(root),
        "images": len(images),
        "missing_labels": missing,
        "empty_labels": empty,
        "annotated_images": sum(v > 0 for v in instances),
        "instances": int(sum(instances)),
        "instances_per_image": percentile([float(v) for v in instances]),
        "classes": dict(classes),
        "invalid_rows": invalid,
        "tiny_under_3px": tiny,
        "extreme_aspect": extreme_aspect,
        "box_width_norm": percentile(widths),
        "box_height_norm": percentile(heights),
        "box_area_norm": percentile(areas),
        "box_aspect": percentile(aspects),
        "min_side_pixels": percentile(pixel_sides),
        "image_dimensions_top": dims.most_common(15),
        "exact_duplicate_images": sum(v - 1 for v in duplicate_groups.values() if v > 1),
        "highest_instance_images": [
            {"image": name, "instances": count}
            for count, name in sorted(highest, reverse=True)[:20]
        ],
    }, hashes)


def main() -> None:
    report = {}
    all_hashes: dict[str, list[str]] = {}
    for name, root in DATASETS.items():
        report[name], hashes = audit_one(root)
        for filename, digest in hashes.items():
            all_hashes.setdefault(digest, []).append(f"{name}/{filename}")
    cross = [paths for paths in all_hashes.values() if len(paths) > 1]
    report["cross_dataset_exact_duplicate_groups"] = len(cross)
    report["cross_dataset_exact_duplicate_examples"] = cross[:20]
    output = Path(__file__).resolve().parents[1] / "tests" / "user_dataset_audit.json"
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=True, indent=2))
    print(f"saved={output}")


if __name__ == "__main__":
    main()
