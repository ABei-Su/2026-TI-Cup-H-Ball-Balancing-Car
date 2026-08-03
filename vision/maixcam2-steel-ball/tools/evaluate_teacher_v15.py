"""Evaluate 640px teacher models for conservative V15 pseudo labelling.

The source web set has 276 hand-labelled images and 720 images whose empty
label files are *not* negatives. This script measures full-frame and tiled
inference against hand labels and never edits the source dataset.
"""

from __future__ import annotations

import argparse
import json
import os
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


DEFAULT_DATA = Path(r"training\钢球\extracted\web_996_mixed\xunlian300")
DEFAULT_MODEL = Path(r"training\钢球\steelball_yolo11n_640_best.pt")
THRESHOLDS = (0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.50, 0.60, 0.70)


@dataclass
class Record:
    image: Path
    boxes: np.ndarray


def read_image(path: Path) -> np.ndarray:
    image = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"cannot decode {path}")
    return image


def read_yolo_labels(path: Path, width: int, height: int) -> np.ndarray:
    boxes = []
    for line in path.read_text(encoding="utf-8", errors="ignore").splitlines():
        fields = line.split()
        if len(fields) != 5:
            continue
        try:
            _, xc, yc, bw, bh = map(float, fields)
        except ValueError:
            continue
        x1, y1 = (xc - bw * 0.5) * width, (yc - bh * 0.5) * height
        x2, y2 = (xc + bw * 0.5) * width, (yc + bh * 0.5) * height
        if x2 > x1 and y2 > y1:
            boxes.append((x1, y1, x2, y2))
    return np.asarray(boxes, dtype=np.float32).reshape(-1, 4)


def iou_matrix(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    if len(a) == 0 or len(b) == 0:
        return np.zeros((len(a), len(b)), dtype=np.float32)
    lt = np.maximum(a[:, None, :2], b[None, :, :2])
    rb = np.minimum(a[:, None, 2:], b[None, :, 2:])
    wh = np.maximum(0.0, rb - lt)
    inter = wh[..., 0] * wh[..., 1]
    area_a = (a[:, 2] - a[:, 0]) * (a[:, 3] - a[:, 1])
    area_b = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
    return inter / np.maximum(area_a[:, None] + area_b[None, :] - inter, 1e-9)


def greedy_match(gt: np.ndarray, pred: np.ndarray, scores: np.ndarray,
                 threshold: float = 0.5):
    order = np.argsort(-scores)
    used = np.zeros(len(gt), dtype=bool)
    matched_gt = np.zeros(len(gt), dtype=bool)
    tp = fp = 0
    overlaps = iou_matrix(pred, gt)
    for index in order:
        if len(gt) == 0:
            fp += 1
            continue
        candidates = np.where(~used)[0]
        if len(candidates) == 0:
            fp += 1
            continue
        best = int(candidates[int(np.argmax(overlaps[index, candidates]))])
        if overlaps[index, best] >= threshold:
            used[best] = True
            matched_gt[best] = True
            tp += 1
        else:
            fp += 1
    return tp, fp, int(len(gt) - tp), matched_gt


def nms(boxes: np.ndarray, scores: np.ndarray, threshold: float = 0.50,
        max_det: int = 1000):
    if len(boxes) == 0:
        return boxes.reshape(-1, 4), scores
    order, keep = np.argsort(-scores), []
    while len(order) and len(keep) < max_det:
        current = int(order[0])
        keep.append(current)
        if len(order) == 1:
            break
        overlaps = iou_matrix(boxes[order[1:]], boxes[current:current + 1])[:, 0]
        order = order[1:][overlaps < threshold]
    keep = np.asarray(keep, dtype=int)
    return boxes[keep], scores[keep]


def tile_origins(width: int, height: int, tile: int, overlap: float):
    step = max(1, int(round(tile * (1.0 - overlap))))
    xs = list(range(0, max(1, width - tile + 1), step))
    ys = list(range(0, max(1, height - tile + 1), step))
    if not xs or xs[-1] != max(0, width - tile):
        xs.append(max(0, width - tile))
    if not ys or ys[-1] != max(0, height - tile):
        ys.append(max(0, height - tile))
    return [(x, y) for y in ys for x in xs]


def predict_full(model: YOLO, image: np.ndarray, conf: float):
    result = model.predict(image, imgsz=640, conf=conf, iou=0.50,
                           max_det=1000, device=0, half=True,
                           verbose=False)[0]
    return (result.boxes.xyxy.cpu().numpy().astype(np.float32),
            result.boxes.conf.cpu().numpy().astype(np.float32))


def predict_tiled(model: YOLO, image: np.ndarray, conf: float,
                  tile: int = 640, overlap: float = 0.20):
    height, width = image.shape[:2]
    origins = tile_origins(width, height, tile, overlap)
    crops, offsets = [], []
    for x, y in origins:
        crops.append(image[y:min(height, y + tile), x:min(width, x + tile)])
        offsets.append((x, y))
    all_boxes, all_scores = [], []
    for start in range(0, len(crops), 24):
        batch = crops[start:start + 24]
        results = model.predict(batch, imgsz=640, conf=conf, iou=0.50,
                                max_det=1000, batch=len(batch), device=0,
                                half=True, verbose=False)
        for offset, result in enumerate(results):
            boxes = result.boxes.xyxy.cpu().numpy().astype(np.float32)
            scores = result.boxes.conf.cpu().numpy().astype(np.float32)
            x, y = offsets[start + offset]
            if len(boxes):
                boxes[:, [0, 2]] += x
                boxes[:, [1, 3]] += y
                all_boxes.append(boxes)
                all_scores.append(scores)
    if not all_boxes:
        return np.empty((0, 4), np.float32), np.empty((0,), np.float32)
    return nms(np.concatenate(all_boxes), np.concatenate(all_scores), 0.50)


def summarize(records, predictions):
    result = {}
    for threshold in THRESHOLDS:
        tp = fp = fn = 0
        totals = {"tiny_lt8": 0, "small_8_16": 0,
                  "medium_16_32": 0, "large_ge32": 0}
        hits = dict.fromkeys(totals, 0)
        for record, (boxes, scores) in zip(records, predictions):
            mask = scores >= threshold
            a, b, c, matched = greedy_match(record.boxes, boxes[mask], scores[mask])
            tp, fp, fn = tp + a, fp + b, fn + c
            if len(record.boxes):
                sides = np.minimum(record.boxes[:, 2] - record.boxes[:, 0],
                                   record.boxes[:, 3] - record.boxes[:, 1])
                for side, hit in zip(sides, matched):
                    key = ("tiny_lt8" if side < 8 else "small_8_16" if side < 16
                           else "medium_16_32" if side < 32 else "large_ge32")
                    totals[key] += 1
                    hits[key] += int(hit)
        precision = tp / max(1, tp + fp)
        recall = tp / max(1, tp + fn)
        result[f"{threshold:.2f}"] = {
            "tp": tp, "fp": fp, "fn": fn,
            "precision": precision, "recall": recall,
            "f1": 2 * precision * recall / max(1e-9, precision + recall),
            "recall_by_original_min_side_px": {
                key: hits[key] / max(1, totals[key]) for key in totals},
            "count_by_original_min_side_px": totals,
        }
    return result


def agreement_fusion(full, tiled, high_conf=0.70, low_conf=0.20,
                     support_iou=0.45):
    """Keep high-confidence full detections or detections supported by a tile."""
    full_boxes, full_scores = full
    tile_boxes, tile_scores = tiled
    keep = full_scores >= high_conf
    if len(full_boxes) and len(tile_boxes):
        support = iou_matrix(full_boxes, tile_boxes)
        supported = ((support >= support_iou) &
                     (tile_scores[None, :] >= low_conf)).any(axis=1)
        keep |= (full_scores >= low_conf) & supported
    boxes, scores = full_boxes[keep], full_scores[keep]
    return nms(boxes, scores, 0.50)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", type=Path, default=DEFAULT_DATA)
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--output", type=Path,
                        default=PROJECT / "tests" / "v15_teacher_eval.json")
    args = parser.parse_args()
    records = []
    for image_path in sorted((args.data / "images").iterdir()):
        label = args.data / "labels" / f"{image_path.stem}.txt"
        if not label.exists() or not label.read_text(
                encoding="utf-8", errors="ignore").strip():
            continue
        image = read_image(image_path)
        records.append(Record(image_path, read_yolo_labels(
            label, image.shape[1], image.shape[0])))
        if args.limit and len(records) >= args.limit:
            break
    model = YOLO(str(args.model))
    full_predictions, tiled_predictions = [], []
    for index, record in enumerate(records, 1):
        image = read_image(record.image)
        full_predictions.append(predict_full(model, image, 0.05))
        tiled_predictions.append(predict_tiled(model, image, 0.05))
        if index % 20 == 0 or index == len(records):
            print(f"evaluated {index}/{len(records)}", flush=True)
    report = {
        "model": str(args.model), "data": str(args.data),
        "annotated_images": len(records),
        "instances": int(sum(len(r.boxes) for r in records)),
        "full_640": summarize(records, full_predictions),
        "tiled_640_overlap20": summarize(records, tiled_predictions),
        "agreement_full070_or_both020": summarize(
            records, [agreement_fusion(a, b) for a, b in zip(
                full_predictions, tiled_predictions)]),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2),
                           encoding="utf-8")
    print(json.dumps(report, ensure_ascii=True, indent=2))
    print(args.output)


if __name__ == "__main__":
    main()
