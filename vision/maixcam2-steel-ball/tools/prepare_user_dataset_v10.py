"""Build a conservative fine-tuning set that preserves the supplied model's recall."""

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


SOURCE_MODEL = Path(r"training\钢球\steelball_yolo11n_640_best.pt")
WEB = Path(r"training\钢球\extracted\web_996_mixed\xunlian300")
V8 = PROJECT / "datasets" / "user_steelball_v8"
V9 = PROJECT / "datasets" / "user_steelball_v9"
OUTPUT = PROJECT / "datasets" / "user_steelball_v10"
VIDEO_DIR = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07"
)
VIDEO_NEGATIVE = VIDEO_DIR / "ad955df52afbae109714f1c7b532a1fc.mp4"
VIDEO_POSITIVES = {
    "product": (VIDEO_DIR / "aed1d653118d31929656516913c6f538.mp4", 0.24),
    "large": (VIDEO_DIR / "916413bfd632f7dbaf1206af6a0bc064.mp4", 0.14),
}
IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".webp", ".bmp"}


def link_or_copy(source: Path, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.exists():
        return
    try:
        os.link(source, destination)
    except OSError:
        shutil.copy2(source, destination)


def write_label(path: Path, lines: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")


def copy_dataset(source: Path, split: str, prefix: str, report: Counter) -> None:
    for image_path in sorted((source / "images" / split).iterdir()):
        if image_path.suffix.lower() not in IMAGE_EXTS:
            continue
        label_path = source / "labels" / split / f"{image_path.stem}.txt"
        stem = f"{prefix}_{image_path.stem}"
        link_or_copy(image_path, OUTPUT / "images" / split / f"{stem}{image_path.suffix.lower()}")
        link_or_copy(label_path, OUTPUT / "labels" / split / f"{stem}.txt")
        report[f"{prefix}_{split}_images"] += 1


def predictions_to_labels(result, shape: tuple[int, int], threshold: float) -> list[str]:
    height, width = shape
    lines = []
    if result.boxes is None:
        return lines
    boxes = result.boxes.xyxy.cpu().numpy()
    scores = result.boxes.conf.cpu().numpy()
    for box, score in zip(boxes, scores):
        if float(score) < threshold:
            continue
        x1, y1, x2, y2 = map(float, box)
        bw, bh = x2 - x1, y2 - y1
        aspect = bw / max(bh, 1e-6)
        side = max(bw, bh)
        if not 0.60 <= aspect <= 1.67 or side < 6 or side > 0.92 * max(width, height):
            continue
        xc = np.clip((x1 + x2) * 0.5 / width, 0, 1)
        yc = np.clip((y1 + y2) * 0.5 / height, 0, 1)
        nw = np.clip(bw / width, 1e-6, 1)
        nh = np.clip(bh / height, 1e-6, 1)
        lines.append(f"0 {xc:.6f} {yc:.6f} {nw:.6f} {nh:.6f}")
    return lines


def add_web_pseudo(model: YOLO, report: Counter) -> None:
    candidates = []
    for image_path in sorted((WEB / "images").iterdir()):
        if image_path.suffix.lower() not in IMAGE_EXTS:
            continue
        label_path = WEB / "labels" / f"{image_path.stem}.txt"
        if label_path.exists() and label_path.read_text(encoding="utf-8", errors="ignore").strip():
            continue
        candidates.append(image_path)

    for start in range(0, len(candidates), 24):
        paths = candidates[start:start + 24]
        results = model.predict(
            [str(path) for path in paths], imgsz=640, conf=0.18, iou=0.50,
            max_det=300, batch=len(paths), device=0, half=True, verbose=False,
        )
        for image_path, result in zip(paths, results):
            height, width = result.orig_shape
            lines = predictions_to_labels(result, (height, width), 0.25)
            if not lines:
                report["web_pseudo_rejected_images"] += 1
                continue
            stem = f"pseudo_web_{image_path.stem}"
            link_or_copy(image_path, OUTPUT / "images" / "train" / f"{stem}{image_path.suffix.lower()}")
            write_label(OUTPUT / "labels" / "train" / f"{stem}.txt", lines)
            report["web_pseudo_images"] += 1
            report["web_pseudo_instances"] += len(lines)


def read_sampled_frames(path: Path, every: int) -> list[tuple[int, np.ndarray]]:
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise FileNotFoundError(path)
    frames = []
    index = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if index % every == 0:
            frames.append((index, frame))
        index += 1
    cap.release()
    return frames


def add_video_pseudo(model: YOLO, report: Counter) -> None:
    for video_name, (path, threshold) in VIDEO_POSITIVES.items():
        samples = read_sampled_frames(path, every=3)
        for start in range(0, len(samples), 24):
            batch = samples[start:start + 24]
            frames = [frame for _, frame in batch]
            results = model.predict(
                frames, imgsz=640, conf=max(0.08, threshold - 0.06), iou=0.50,
                max_det=80, batch=len(frames), device=0, half=True, verbose=False,
            )
            for (frame_index, frame), result in zip(batch, results):
                lines = predictions_to_labels(result, frame.shape[:2], threshold)
                if not lines:
                    continue
                stem = f"pseudo_{video_name}_{frame_index:05d}"
                destination = OUTPUT / "images" / "train" / f"{stem}.jpg"
                destination.parent.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(destination), frame, [cv2.IMWRITE_JPEG_QUALITY, 94])
                write_label(OUTPUT / "labels" / "train" / f"{stem}.txt", lines)
                report[f"{video_name}_pseudo_images"] += 1
                report[f"{video_name}_pseudo_instances"] += len(lines)


def add_raw_hard_negatives(report: Counter) -> None:
    samples = read_sampled_frames(VIDEO_NEGATIVE, every=2)
    for order, (_, frame) in enumerate(samples):
        stem = f"raw_hardneg_{order:04d}"
        destination = OUTPUT / "images" / "train" / f"{stem}.jpg"
        destination.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(destination), frame, [cv2.IMWRITE_JPEG_QUALITY, 93])
        write_label(OUTPUT / "labels" / "train" / f"{stem}.txt", [])
        report["raw_hardneg_train_images"] += 1


def main() -> None:
    if OUTPUT.exists():
        raise FileExistsError(f"refusing to overwrite existing dataset: {OUTPUT}")
    report: Counter[str] = Counter()

    # Ground-truth core and held-out validation.
    copy_dataset(V8, "train", "gt", report)
    copy_dataset(V8, "val", "gt", report)

    # Only the real object-focused crops from V9; exclude synthetic and augmented negatives.
    for image_path in sorted((V9 / "images" / "train").glob("focus_*")):
        label_path = V9 / "labels" / "train" / f"{image_path.stem}.txt"
        link_or_copy(image_path, OUTPUT / "images" / "train" / image_path.name)
        link_or_copy(label_path, OUTPUT / "labels" / "train" / label_path.name)
        report["focus_train_images"] += 1

    model = YOLO(str(SOURCE_MODEL))
    add_web_pseudo(model, report)
    add_video_pseudo(model, report)
    add_raw_hard_negatives(report)

    report["train_total"] = len(list((OUTPUT / "images" / "train").iterdir()))
    report["val_total"] = len(list((OUTPUT / "images" / "val").iterdir()))
    output_report = PROJECT / "tests" / "user_dataset_v10_prepare.json"
    output_report.write_text(json.dumps(dict(report), indent=2), encoding="utf-8")
    print(json.dumps(dict(report), indent=2))
    print(output_report)


if __name__ == "__main__":
    main()
