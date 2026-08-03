"""Build V9 with object-focused crops, audited large balls and more negatives."""

from __future__ import annotations

import os
import random
import shutil
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
SOURCE = PROJECT / "datasets" / "user_steelball_v8"
OUTPUT = PROJECT / "datasets" / "user_steelball_v9"
SYNTH = PROJECT / "datasets" / "steel_ball_clean_v7"
W, H = 640, 480


def link_tree() -> None:
    for split in ("train", "val"):
        for kind in ("images", "labels"):
            source_dir = SOURCE / kind / split
            output_dir = OUTPUT / kind / split
            output_dir.mkdir(parents=True, exist_ok=True)
            for source in source_dir.iterdir():
                destination = output_dir / source.name
                if destination.exists():
                    continue
                try:
                    os.link(source, destination)
                except OSError:
                    shutil.copy2(source, destination)


def read_labels(path: Path, iw: int, ih: int) -> list[tuple[float, float, float, float]]:
    boxes = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        _, xc, yc, bw, bh = map(float, line.split())
        boxes.append(((xc - bw / 2) * iw, (yc - bh / 2) * ih,
                      (xc + bw / 2) * iw, (yc + bh / 2) * ih))
    return boxes


def focused_crop(image: np.ndarray, boxes, target, rng: random.Random):
    ih, iw = image.shape[:2]
    tx1, ty1, tx2, ty2 = target
    target_w, target_h = tx2 - tx1, ty2 - ty1
    factor = rng.uniform(1.45, 4.2)
    crop_w = max(target_w * factor, target_h * factor * W / H, 72.0)
    crop_h = crop_w * H / W
    crop_w, crop_h = min(float(iw), crop_w), min(float(ih), crop_h)
    cx = (tx1 + tx2) / 2 + rng.uniform(-0.12, 0.12) * crop_w
    cy = (ty1 + ty2) / 2 + rng.uniform(-0.12, 0.12) * crop_h
    x1 = int(round(np.clip(cx - crop_w / 2, 0, iw - crop_w)))
    y1 = int(round(np.clip(cy - crop_h / 2, 0, ih - crop_h)))
    x2, y2 = int(round(x1 + crop_w)), int(round(y1 + crop_h))
    crop = image[y1:y2, x1:x2]
    if crop.size == 0:
        return None, []
    output = cv2.resize(crop, (W, H), interpolation=(
        cv2.INTER_AREA if crop.shape[1] > W else cv2.INTER_CUBIC))
    labels = []
    for bx1, by1, bx2, by2 in boxes:
        ix1, iy1 = max(bx1, x1), max(by1, y1)
        ix2, iy2 = min(bx2, x2), min(by2, y2)
        visible = max(0, ix2 - ix1) * max(0, iy2 - iy1)
        full = max(1e-9, (bx2 - bx1) * (by2 - by1))
        if visible / full < 0.55:
            continue
        nx1, ny1 = (ix1 - x1) / (x2 - x1), (iy1 - y1) / (y2 - y1)
        nx2, ny2 = (ix2 - x1) / (x2 - x1), (iy2 - y1) / (y2 - y1)
        bw, bh = nx2 - nx1, ny2 - ny1
        labels.append(
            f"0 {(nx1+nx2)/2:.6f} {(ny1+ny2)/2:.6f} {bw:.6f} {bh:.6f}"
        )
    if rng.random() < 0.35:
        output = cv2.flip(output, 1)
        flipped = []
        for line in labels:
            cls, xc, yc, bw, bh = line.split()
            flipped.append(f"{cls} {1-float(xc):.6f} {yc} {bw} {bh}")
        labels = flipped
    gain = rng.uniform(0.78, 1.24)
    gamma = rng.uniform(0.78, 1.28)
    output = np.clip(255.0 * np.power(
        np.clip(output.astype(np.float32) * gain, 0, 255) / 255.0, gamma),
        0, 255).astype(np.uint8)
    if rng.random() < 0.35:
        output = cv2.GaussianBlur(output, (0, 0), rng.uniform(0.25, 0.85))
    return output, labels


def add_focused_crops(count: int = 1100) -> int:
    rng = random.Random(20260729)
    sources = []
    for image_path in (SOURCE / "images" / "train").iterdir():
        if not image_path.name.startswith("web_"):
            continue
        label_path = SOURCE / "labels" / "train" / f"{image_path.stem}.txt"
        image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if image is None:
            continue
        boxes = read_labels(label_path, image.shape[1], image.shape[0])
        if boxes:
            sources.append((image_path, image, boxes))
    image_dir, label_dir = OUTPUT / "images" / "train", OUTPUT / "labels" / "train"
    written = 0
    for index in range(count):
        _, image, boxes = rng.choice(sources)
        # Sample targets uniformly by image, preventing dense product piles from
        # dominating solely because they contain hundreds of balls.
        target = rng.choice(boxes)
        crop, labels = focused_crop(image, boxes, target, rng)
        if crop is None or not labels:
            continue
        stem = f"focus_{index:05d}"
        cv2.imwrite(str(image_dir / f"{stem}.jpg"), crop,
                    [cv2.IMWRITE_JPEG_QUALITY, 92])
        (label_dir / f"{stem}.txt").write_text(
            "\n".join(labels) + "\n", encoding="utf-8")
        written += 1
    return written


def add_synthetic(count: int = 900) -> int:
    rng = random.Random(20260730)
    candidates = []
    for label_path in (SYNTH / "labels" / "train").glob("*.txt"):
        lines = [x for x in label_path.read_text(encoding="utf-8").splitlines() if x.strip()]
        if not lines:
            continue
        largest = max(max(float(x.split()[3]), float(x.split()[4])) for x in lines)
        # Strongly favor large targets but retain some distant-ball samples.
        weight = 5 if largest >= 0.25 else 2 if largest >= 0.10 else 1
        candidates.extend([(label_path, lines)] * weight)
    chosen = []
    seen = set()
    while len(chosen) < min(count, len(candidates)):
        label_path, lines = rng.choice(candidates)
        if label_path.stem in seen:
            continue
        seen.add(label_path.stem)
        chosen.append((label_path, lines))
    for index, (label_path, lines) in enumerate(chosen):
        image_path = SYNTH / "images" / "train" / f"{label_path.stem}.jpg"
        destination = OUTPUT / "images" / "train" / f"synth_{index:05d}.jpg"
        try:
            os.link(image_path, destination)
        except OSError:
            shutil.copy2(image_path, destination)
        (OUTPUT / "labels" / "train" / f"synth_{index:05d}.txt").write_text(
            "\n".join(lines) + "\n", encoding="utf-8")
    return len(chosen)


def add_negative_augmentations(count: int = 650) -> int:
    rng = random.Random(20260731)
    sources = sorted((SOURCE / "images" / "train").glob("hardneg_lab_*.jpg"))
    image_dir, label_dir = OUTPUT / "images" / "train", OUTPUT / "labels" / "train"
    for index in range(count):
        image = cv2.imread(str(rng.choice(sources)), cv2.IMREAD_COLOR)
        ih, iw = image.shape[:2]
        scale = rng.uniform(0.55, 1.0)
        cw, ch = int(iw * scale), int(ih * scale)
        x = rng.randint(0, max(0, iw - cw))
        y = rng.randint(0, max(0, ih - ch))
        crop = cv2.resize(image[y:y + ch, x:x + cw], (W, H),
                          interpolation=cv2.INTER_AREA)
        if rng.random() < 0.5:
            crop = cv2.flip(crop, 1)
        gamma = rng.uniform(0.65, 1.50)
        crop = np.clip(255.0 * np.power(crop.astype(np.float32) / 255.0, gamma),
                       0, 255).astype(np.uint8)
        if rng.random() < 0.45:
            crop = cv2.GaussianBlur(crop, (0, 0), rng.uniform(0.25, 1.1))
        stem = f"hardneg_aug_{index:05d}"
        cv2.imwrite(str(image_dir / f"{stem}.jpg"), crop,
                    [cv2.IMWRITE_JPEG_QUALITY, rng.randint(55, 93)])
        (label_dir / f"{stem}.txt").write_text("", encoding="utf-8")
    return count


def main() -> None:
    link_tree()
    focused = add_focused_crops()
    synthetic = add_synthetic()
    negatives = add_negative_augmentations()
    print(f"output={OUTPUT}")
    print(f"focused={focused} audited_synthetic={synthetic} hard_negatives={negatives}")


if __name__ == "__main__":
    main()
