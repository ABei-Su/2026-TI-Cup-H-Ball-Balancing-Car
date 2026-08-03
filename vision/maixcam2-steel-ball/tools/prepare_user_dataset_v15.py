"""Build the V15 steel-ball dataset from clean, completed annotations.

Key rules:
* Empty labels in the 996-image web set are never treated as negatives.
* Hand labels have priority; a 640px teacher completes missed balls.
* Original images and their 640px slices stay in the same split.
* Exact duplicate real-video frames are removed.
* User-confirmed no-ball Maix previews become hard negatives.
"""

from __future__ import annotations

import hashlib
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

from evaluate_teacher_v15 import (
    DEFAULT_DATA, DEFAULT_MODEL, iou_matrix, predict_full, predict_tiled,
    read_image, read_yolo_labels,
)
from maix_screen_roi import detect_preview_quad, warp_preview


OUTPUT = PROJECT / "datasets" / "user_steelball_v15"
REAL = Path(r"training\钢球\extracted\real_784_labeled\dataset")
V14 = PROJECT / "datasets" / "user_steelball_v14"
NEW_VIDEO = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07\404f5f07c14a228431420a45d1ffd674.mp4"
)
TILE = 640
OVERLAP = 0.20
PSEUDO_CONF = 0.10


def split_for(group: str, train_fraction: float = 0.84) -> str:
    value = int(hashlib.sha1(group.encode("utf-8")).hexdigest()[:8], 16)
    return "train" if value / 0xFFFFFFFF < train_fraction else "val"


def valid_geometry(boxes: np.ndarray, scores: np.ndarray,
                   width: int, height: int):
    if len(boxes) == 0:
        return boxes.reshape(-1, 4), scores
    wh = boxes[:, 2:] - boxes[:, :2]
    aspect = wh[:, 0] / np.maximum(wh[:, 1], 1e-9)
    side = np.minimum(wh[:, 0], wh[:, 1])
    area = wh[:, 0] * wh[:, 1]
    strict_tiny = (side >= 12) | ((aspect >= 0.70) & (aspect <= 1.43))
    mask = (
        (side >= 3.0) & (aspect >= 0.55) & (aspect <= 1.82) &
        (area <= 0.80 * width * height) & strict_tiny
    )
    return boxes[mask], scores[mask]


def priority_nms(boxes: np.ndarray, scores: np.ndarray,
                 threshold: float = 0.32):
    if len(boxes) == 0:
        return boxes.reshape(-1, 4), scores
    order = np.argsort(-scores)
    keep = []
    while len(order):
        current = int(order[0])
        keep.append(current)
        if len(order) == 1:
            break
        overlap = iou_matrix(boxes[order[1:]],
                             boxes[current:current + 1])[:, 0]
        order = order[1:][overlap < threshold]
    keep = np.asarray(keep, dtype=int)
    return boxes[keep], scores[keep]


def completed_labels(model: YOLO, image: np.ndarray,
                     manual: np.ndarray):
    height, width = image.shape[:2]
    full_boxes, full_scores = predict_full(model, image, 0.05)
    tile_boxes, tile_scores = predict_tiled(
        model, image, 0.05, tile=TILE, overlap=OVERLAP)
    full_boxes, full_scores = valid_geometry(
        full_boxes, full_scores, width, height)
    tile_boxes, tile_scores = valid_geometry(
        tile_boxes, tile_scores, width, height)

    # Low-score teacher outputs are accepted only when the second view agrees.
    selected_boxes, selected_scores = [], []
    if len(full_boxes):
        supported = np.zeros(len(full_boxes), bool)
        if len(tile_boxes):
            supported = ((iou_matrix(full_boxes, tile_boxes) >= 0.35) &
                         (tile_scores[None, :] >= PSEUDO_CONF)).any(axis=1)
        mask = (full_scores >= 0.22) | (
            (full_scores >= PSEUDO_CONF) & supported)
        selected_boxes.append(full_boxes[mask])
        selected_scores.append(full_scores[mask])
    if len(tile_boxes):
        supported = np.zeros(len(tile_boxes), bool)
        if len(full_boxes):
            supported = ((iou_matrix(tile_boxes, full_boxes) >= 0.35) &
                         (full_scores[None, :] >= PSEUDO_CONF)).any(axis=1)
        mask = (tile_scores >= 0.30) | (
            (tile_scores >= PSEUDO_CONF) & supported)
        selected_boxes.append(tile_boxes[mask])
        selected_scores.append(tile_scores[mask])

    if selected_boxes:
        pseudo_boxes = np.concatenate(selected_boxes)
        pseudo_scores = np.concatenate(selected_scores)
        pseudo_boxes, pseudo_scores = priority_nms(
            pseudo_boxes, pseudo_scores, 0.32)
    else:
        pseudo_boxes = np.empty((0, 4), np.float32)
        pseudo_scores = np.empty((0,), np.float32)

    # A score above one makes every valid hand label survive duplicate merging.
    if len(manual):
        boxes = np.concatenate((manual, pseudo_boxes))
        scores = np.concatenate((
            np.full(len(manual), 2.0, np.float32), pseudo_scores))
    else:
        boxes, scores = pseudo_boxes, pseudo_scores
    boxes, scores = priority_nms(boxes, scores, 0.32)
    return boxes, scores, {
        "manual": int(len(manual)),
        "pseudo": int(np.count_nonzero(scores <= 1.0)),
        "completed": int(len(boxes)),
    }


def write_sample(image: np.ndarray, boxes: np.ndarray,
                 split: str, stem: str):
    image_dir = OUTPUT / "images" / split
    label_dir = OUTPUT / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    path = image_dir / f"{stem}.jpg"
    cv2.imwrite(str(path), image, [cv2.IMWRITE_JPEG_QUALITY, 95])
    height, width = image.shape[:2]
    lines = []
    for x1, y1, x2, y2 in boxes:
        x1, y1 = max(0.0, x1), max(0.0, y1)
        x2, y2 = min(float(width), x2), min(float(height), y2)
        if x2 <= x1 or y2 <= y1:
            continue
        xc, yc = (x1 + x2) * 0.5 / width, (y1 + y2) * 0.5 / height
        bw, bh = (x2 - x1) / width, (y2 - y1) / height
        lines.append(f"0 {xc:.7f} {yc:.7f} {bw:.7f} {bh:.7f}")
    (label_dir / f"{stem}.txt").write_text(
        "\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")


def tile_origins(width: int, height: int):
    step = int(round(TILE * (1.0 - OVERLAP)))
    xs = list(range(0, max(1, width - TILE + 1), step))
    ys = list(range(0, max(1, height - TILE + 1), step))
    if not xs or xs[-1] != max(0, width - TILE):
        xs.append(max(0, width - TILE))
    if not ys or ys[-1] != max(0, height - TILE):
        ys.append(max(0, height - TILE))
    return [(x, y) for y in ys for x in xs]


def write_full_and_tiles(image: np.ndarray, boxes: np.ndarray,
                         split: str, stem: str, report: Counter):
    write_sample(image, boxes, split, f"{stem}_full")
    report[f"{split}_full"] += 1
    height, width = image.shape[:2]
    if width <= TILE and height <= TILE:
        return
    centers = (boxes[:, :2] + boxes[:, 2:]) * 0.5 if len(boxes) else np.empty((0, 2))
    areas = ((boxes[:, 2] - boxes[:, 0]) *
             (boxes[:, 3] - boxes[:, 1])) if len(boxes) else np.empty(0)
    for tile_index, (x, y) in enumerate(tile_origins(width, height)):
        x2, y2 = min(width, x + TILE), min(height, y + TILE)
        if len(boxes):
            center_mask = ((centers[:, 0] >= x) & (centers[:, 0] < x2) &
                           (centers[:, 1] >= y) & (centers[:, 1] < y2))
            chosen = boxes[center_mask].copy()
            original_area = areas[center_mask]
            if len(chosen):
                chosen[:, [0, 2]] = np.clip(chosen[:, [0, 2]], x, x2) - x
                chosen[:, [1, 3]] = np.clip(chosen[:, [1, 3]], y, y2) - y
                clipped_area = ((chosen[:, 2] - chosen[:, 0]) *
                                (chosen[:, 3] - chosen[:, 1]))
                chosen = chosen[clipped_area / np.maximum(
                    original_area, 1e-9) >= 0.65]
        else:
            chosen = np.empty((0, 4), np.float32)
        # Retain all positive tiles and a deterministic 8% of background tiles.
        retain_background = (
            int(hashlib.sha1(f"{stem}:{tile_index}".encode()).hexdigest()[:4],
                16) / 0xFFFF < 0.08
        )
        if not len(chosen) and not retain_background:
            continue
        crop = image[y:y2, x:x2]
        write_sample(crop, chosen, split, f"{stem}_tile{tile_index:02d}")
        report[f"{split}_tiles"] += 1


def prepare_web(model: YOLO, report: Counter):
    images = sorted((DEFAULT_DATA / "images").iterdir())
    for index, path in enumerate(images, 1):
        image = read_image(path)
        label = DEFAULT_DATA / "labels" / f"{path.stem}.txt"
        manual = (read_yolo_labels(label, image.shape[1], image.shape[0])
                  if label.exists() and label.stat().st_size else
                  np.empty((0, 4), np.float32))
        manual, _ = valid_geometry(
            manual, np.ones(len(manual), np.float32),
            image.shape[1], image.shape[0])
        boxes, _, counts = completed_labels(model, image, manual)
        split = split_for(f"web:{path.stem}")
        write_full_and_tiles(image, boxes, split, f"web_{path.stem}", report)
        report["web_manual_boxes"] += counts["manual"]
        report["web_pseudo_boxes"] += counts["pseudo"]
        report["web_completed_boxes"] += counts["completed"]
        report["web_images"] += 1
        if index % 25 == 0 or index == len(images):
            print(f"web {index}/{len(images)} boxes={report['web_completed_boxes']}",
                  flush=True)


def prepare_real(report: Counter):
    seen = set()
    for path in sorted((REAL / "images").iterdir()):
        digest = hashlib.sha1(path.read_bytes()).hexdigest()
        if digest in seen:
            report["real_exact_duplicates_skipped"] += 1
            continue
        seen.add(digest)
        image = read_image(path)
        label = REAL / "labels" / f"{path.stem}.txt"
        boxes = (read_yolo_labels(label, image.shape[1], image.shape[0])
                 if label.exists() and label.stat().st_size else
                 np.empty((0, 4), np.float32))
        boxes, _ = valid_geometry(
            boxes, np.ones(len(boxes), np.float32),
            image.shape[1], image.shape[0])
        split = split_for(f"real:{digest}")
        write_full_and_tiles(image, boxes, split,
                             f"real_{path.stem.replace('.', '_')}", report)
        report["real_unique_images"] += 1
        report["real_boxes"] += len(boxes)


def link_or_copy(source: Path, destination: Path):
    destination.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(source, destination)
    except OSError:
        shutil.copy2(source, destination)


def prepare_prior_negatives(report: Counter):
    for split in ("train", "val"):
        for label in sorted((V14 / "labels" / split).glob("*.txt")):
            if label.stat().st_size:
                continue
            image = V14 / "images" / split / f"{label.stem}.jpg"
            if not image.exists():
                continue
            stem = f"v14neg_{label.stem}"
            link_or_copy(image, OUTPUT / "images" / split / f"{stem}.jpg")
            (OUTPUT / "labels" / split / f"{stem}.txt").write_text(
                "", encoding="utf-8")
            report[f"{split}_prior_negatives"] += 1


def remove_overlay(image: np.ndarray):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    masks = [
        cv2.inRange(hsv, np.array((34, 65, 65)), np.array((100, 255, 255))),
        cv2.inRange(hsv, np.array((10, 90, 90)), np.array((40, 255, 255))),
        cv2.inRange(hsv, np.array((0, 120, 100)), np.array((9, 255, 255))),
        cv2.inRange(hsv, np.array((170, 120, 100)), np.array((179, 255, 255))),
    ]
    mask = masks[0]
    for item in masks[1:]:
        mask = cv2.bitwise_or(mask, item)
    mask = cv2.dilate(mask, np.ones((3, 3), np.uint8), iterations=1)
    return cv2.inpaint(image, mask, 3, cv2.INPAINT_TELEA)


def prepare_new_video_negatives(report: Counter):
    cap = cv2.VideoCapture(str(NEW_VIDEO))
    previous = None
    index = 0
    saved = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        quad = detect_preview_quad(frame, previous)
        if quad is not None:
            previous = quad
        # Visual audit confirmed this interval contains keyboard/screens/cups
        # and no steel balls. Sampling every fourth frame limits correlation.
        if 285 <= index <= 390 and index % 4 == 1 and quad is not None:
            preview = remove_overlay(warp_preview(frame, quad))
            split = "train" if index <= 350 else "val"
            write_sample(preview, np.empty((0, 4), np.float32), split,
                         f"v15new_neg_{index:04d}")
            report[f"{split}_new_video_negatives"] += 1
            saved.append(index)
        index += 1
    cap.release()
    report["new_video_negative_frames"] = saved


def write_config_and_report(report: Counter):
    config = PROJECT / "configs" / "steel_ball_user_v15.yaml"
    config.write_text(
        f"path: {OUTPUT.as_posix()}\n"
        "train: images/train\n"
        "val: images/val\n"
        "names:\n  0: steel_ball\n",
        encoding="utf-8")
    for split in ("train", "val"):
        report[f"{split}_images"] = len(list(
            (OUTPUT / "images" / split).glob("*.jpg")))
        report[f"{split}_positive"] = sum(
            path.stat().st_size > 0 for path in
            (OUTPUT / "labels" / split).glob("*.txt"))
        report[f"{split}_negative"] = sum(
            path.stat().st_size == 0 for path in
            (OUTPUT / "labels" / split).glob("*.txt"))
    payload = dict(report)
    payload["output"] = str(OUTPUT)
    payload["config"] = str(config)
    destination = PROJECT / "tests" / "user_dataset_v15_prepare.json"
    destination.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                           encoding="utf-8")
    print(json.dumps(payload, ensure_ascii=True, indent=2))
    print(destination)


def main():
    if OUTPUT.exists():
        raise FileExistsError(f"refusing to overwrite {OUTPUT}")
    report = Counter()
    model = YOLO(str(DEFAULT_MODEL))
    prepare_web(model, report)
    prepare_real(report)
    prepare_prior_negatives(report)
    prepare_new_video_negatives(report)
    write_config_and_report(report)


if __name__ == "__main__":
    main()
