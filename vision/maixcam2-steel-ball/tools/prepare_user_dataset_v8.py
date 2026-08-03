"""Prepare a deduplicated, sanitized steel-ball dataset from user archives."""

from __future__ import annotations

import hashlib
import json
import os
import random
import shutil
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
SOURCE = Path(r"training\钢球\extracted")
WEB = SOURCE / "web_996_mixed" / "xunlian300"
REAL = SOURCE / "real_784_labeled" / "dataset"
OUTPUT = PROJECT / "datasets" / "user_steelball_v8"
NEGATIVE_VIDEO = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07\ad955df52afbae109714f1c7b532a1fc.mp4"
)
IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".webp", ".bmp"}


def read_image(path: Path):
    return cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)


def parse_label(path: Path, iw: int, ih: int) -> tuple[list[str], int]:
    """Clip small boundary overshoots and reject malformed/non-spherical boxes."""
    cleaned: list[str] = []
    rejected = 0
    if not path.exists():
        return cleaned, rejected
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        fields = raw.split()
        if len(fields) != 5:
            rejected += 1
            continue
        try:
            cls = int(float(fields[0]))
            xc, yc, bw, bh = map(float, fields[1:])
        except ValueError:
            rejected += 1
            continue
        if cls != 0 or not np.isfinite([xc, yc, bw, bh]).all() or bw <= 0 or bh <= 0:
            rejected += 1
            continue
        x1 = float(np.clip(xc - bw / 2, 0, 1))
        y1 = float(np.clip(yc - bh / 2, 0, 1))
        x2 = float(np.clip(xc + bw / 2, 0, 1))
        y2 = float(np.clip(yc + bh / 2, 0, 1))
        pixel_w, pixel_h = (x2 - x1) * iw, (y2 - y1) * ih
        aspect = pixel_w / max(1e-9, pixel_h)
        if min(pixel_w, pixel_h) < 3.0 or not 0.42 <= aspect <= 2.35:
            rejected += 1
            continue
        xc2, yc2 = (x1 + x2) / 2, (y1 + y2) / 2
        bw2, bh2 = x2 - x1, y2 - y1
        cleaned.append(f"0 {xc2:.6f} {yc2:.6f} {bw2:.6f} {bh2:.6f}")
    return cleaned, rejected


def place(image_path: Path, lines: list[str], split: str, stem: str) -> None:
    image_dir, label_dir = OUTPUT / "images" / split, OUTPUT / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    destination = image_dir / f"{stem}{image_path.suffix.lower()}"
    if not destination.exists():
        try:
            os.link(image_path, destination)
        except OSError:
            shutil.copy2(image_path, destination)
    (label_dir / f"{stem}.txt").write_text(
        "\n".join(lines) + ("\n" if lines else ""), encoding="utf-8"
    )


def prepare_web(report: dict) -> None:
    rng = random.Random(20260727)
    candidates = []
    for image_path in sorted((WEB / "images").iterdir()):
        if image_path.suffix.lower() not in IMAGE_EXTS:
            continue
        image = read_image(image_path)
        if image is None:
            report["web_unreadable"] += 1
            continue
        ih, iw = image.shape[:2]
        lines, rejected = parse_label(WEB / "labels" / f"{image_path.stem}.txt", iw, ih)
        report["web_rejected_boxes"] += rejected
        if 1 <= len(lines) <= 100:
            candidates.append((image_path, lines))
        elif len(lines) > 100:
            report["web_dense_images_held_out"] += 1
    # Stratify by object-count bins before split.
    groups: dict[str, list] = defaultdict(list)
    for item in candidates:
        n = len(item[1])
        key = "1_10" if n <= 10 else "11_30" if n <= 30 else "31_60" if n <= 60 else "61_100"
        groups[key].append(item)
    for key, items in sorted(groups.items()):
        rng.shuffle(items)
        val_count = max(1, round(len(items) * 0.18))
        for index, (image_path, lines) in enumerate(items):
            split = "val" if index < val_count else "train"
            place(image_path, lines, split, f"web_{image_path.stem}")
            report[f"web_{split}_images"] += 1
            report[f"web_{split}_instances"] += len(lines)


def canonical_real_records(report: dict):
    by_hash: dict[str, list[tuple[Path, list[str]]]] = defaultdict(list)
    for image_path in sorted((REAL / "images").iterdir()):
        if image_path.suffix.lower() not in IMAGE_EXTS:
            continue
        image = read_image(image_path)
        if image is None:
            report["real_unreadable"] += 1
            continue
        ih, iw = image.shape[:2]
        lines, rejected = parse_label(REAL / "labels" / f"{image_path.stem}.txt", iw, ih)
        report["real_rejected_boxes"] += rejected
        digest = hashlib.sha1(image_path.read_bytes()).hexdigest()
        by_hash[digest].append((image_path, lines))
    report["real_input_images"] = sum(len(v) for v in by_hash.values())
    report["real_unique_images"] = len(by_hash)
    for records in by_hash.values():
        variants: dict[str, list[tuple[Path, list[str]]]] = defaultdict(list)
        for record in records:
            signature = hashlib.sha1("\n".join(sorted(record[1])).encode()).hexdigest()
            variants[signature].append(record)
        # Majority label variant; for ties prefer the more complete annotation.
        winner = max(variants.values(), key=lambda values: (len(values), len(values[0][1])))
        yield winner[0]


def prepare_real(report: dict) -> None:
    # Keep video 2 as a source-level validation set. Exact/nearby video frames
    # cannot leak between training and validation.
    for image_path, lines in canonical_real_records(report):
        source_video = image_path.name.split(".")[0]
        split = "val" if source_video == "2" else "train"
        place(image_path, lines, split, f"real_{image_path.stem}")
        report[f"real_{split}_images"] += 1
        report[f"real_{split}_instances"] += len(lines)


def prepare_negative_video(report: dict) -> None:
    cap = cv2.VideoCapture(str(NEGATIVE_VIDEO))
    if not cap.isOpened():
        raise FileNotFoundError(NEGATIVE_VIDEO)
    count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    indices = np.linspace(0, max(0, count - 1), 105, dtype=int)
    for order, frame_index in enumerate(indices):
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(frame_index))
        ok, frame = cap.read()
        if not ok:
            continue
        # Last 30% stays validation-only, giving an honest unseen-time segment.
        split = "train" if order < 74 else "val"
        destination = OUTPUT / "images" / split / f"hardneg_lab_{order:04d}.jpg"
        destination.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(destination), frame, [cv2.IMWRITE_JPEG_QUALITY, 93])
        label = OUTPUT / "labels" / split / f"hardneg_lab_{order:04d}.txt"
        label.parent.mkdir(parents=True, exist_ok=True)
        label.write_text("", encoding="utf-8")
        report[f"hardneg_{split}_images"] += 1
    cap.release()


def main() -> None:
    report: Counter[str] = Counter()
    prepare_web(report)
    prepare_real(report)
    prepare_negative_video(report)
    result = dict(report)
    result["output"] = str(OUTPUT)
    report_path = PROJECT / "tests" / "user_dataset_v8_prepare.json"
    report_path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(result, ensure_ascii=True, indent=2))
    print(f"saved={report_path}")


if __name__ == "__main__":
    main()
