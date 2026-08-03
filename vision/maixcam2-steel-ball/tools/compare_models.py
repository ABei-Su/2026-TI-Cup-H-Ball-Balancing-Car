"""Cross-evaluate V1/V2 models with size-binned recall and false positives."""

from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def load_gt(label_path: Path, width: int = 640, height: int = 480) -> list[np.ndarray]:
    boxes = []
    if not label_path.exists():
        return boxes
    for line in label_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        _, xc, yc, bw, bh = map(float, line.split())
        x, y, w, h = xc * width, yc * height, bw * width, bh * height
        boxes.append(np.asarray([x - w / 2, y - h / 2, x + w / 2, y + h / 2],
                                dtype=np.float32))
    return boxes


def iou_one_to_many(box: np.ndarray, others: np.ndarray) -> np.ndarray:
    if len(others) == 0:
        return np.empty(0, dtype=np.float32)
    x1 = np.maximum(box[0], others[:, 0])
    y1 = np.maximum(box[1], others[:, 1])
    x2 = np.minimum(box[2], others[:, 2])
    y2 = np.minimum(box[3], others[:, 3])
    inter = np.maximum(0, x2 - x1) * np.maximum(0, y2 - y1)
    area1 = max(0, box[2] - box[0]) * max(0, box[3] - box[1])
    area2 = np.maximum(0, others[:, 2] - others[:, 0]) * np.maximum(0, others[:, 3] - others[:, 1])
    return inter / np.maximum(1e-9, area1 + area2 - inter)


def size_bin(gt: np.ndarray) -> str:
    # Original frames are 640x480 and letterbox to 320: scale factor is 0.5.
    diameter = 0.25 * ((gt[2] - gt[0]) + (gt[3] - gt[1]))
    if diameter < 8:
        return "under_8px"
    if diameter < 16:
        return "8_to_16px"
    return "16px_or_more"


def evaluate(model_path: Path, dataset_root: Path, conf: float, iou: float) -> dict:
    model = YOLO(str(model_path))
    image_paths = sorted((dataset_root / "images" / "val").glob("*.jpg"))
    counters = {key: {"gt": 0, "tp": 0} for key in
                ("under_8px", "8_to_16px", "16px_or_more")}
    total_tp = total_fp = total_gt = negatives = negative_fp_images = 0
    started = time.perf_counter()
    results = model.predict([str(p) for p in image_paths], imgsz=320, conf=conf,
                            iou=iou, batch=128, device=0, verbose=False, stream=True)
    for image_path, result in zip(image_paths, results):
        gt_boxes = load_gt(dataset_root / "labels" / "val" / f"{image_path.stem}.txt")
        pred_boxes = result.boxes.xyxy.cpu().numpy().astype(np.float32)
        pred_conf = result.boxes.conf.cpu().numpy()
        total_gt += len(gt_boxes)
        if not gt_boxes:
            negatives += 1
            if len(pred_boxes):
                negative_fp_images += 1
                total_fp += len(pred_boxes)
            continue
        gt_array = np.asarray(gt_boxes, dtype=np.float32)
        matched = np.zeros(len(gt_boxes), dtype=bool)
        for pred_index in np.argsort(-pred_conf):
            overlaps = iou_one_to_many(pred_boxes[pred_index], gt_array)
            overlaps[matched] = -1
            match = int(np.argmax(overlaps))
            if overlaps[match] >= iou:
                matched[match] = True
                total_tp += 1
            else:
                total_fp += 1
        for index, gt in enumerate(gt_boxes):
            key = size_bin(gt)
            counters[key]["gt"] += 1
            counters[key]["tp"] += int(matched[index])
    elapsed = time.perf_counter() - started
    for values in counters.values():
        values["recall"] = round(values["tp"] / max(1, values["gt"]), 5)
    return {
        "model": str(model_path),
        "dataset": str(dataset_root),
        "images": len(image_paths),
        "ground_truth": total_gt,
        "true_positive": total_tp,
        "false_positive": total_fp,
        "precision": round(total_tp / max(1, total_tp + total_fp), 5),
        "recall": round(total_tp / max(1, total_gt), 5),
        "negative_images": negatives,
        "negative_images_with_fp": negative_fp_images,
        "size_bins": counters,
        "elapsed_seconds": round(elapsed, 3),
        "end_to_end_fps": round(len(image_paths) / max(1e-9, elapsed), 2),
        "conf": conf,
        "iou": iou,
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--iou", type=float, default=0.5)
    parser.add_argument("--output", type=Path,
                        default=PROJECT / "tests" / "v1_v2_comparison.json")
    args = parser.parse_args()
    models = {
        "v1": PROJECT / "artifacts" / "steel_ball_yolo11n_v1_best.pt",
        "v2": PROJECT / "runs" / "steel_ball_yolo11n_v2" / "weights" / "best.pt",
    }
    datasets = {
        "v1_validation": PROJECT / "datasets" / "steel_ball_synth",
        "v2_hard_validation": PROJECT / "datasets" / "steel_ball_synth_v2",
    }
    report = {}
    for model_name, model_path in models.items():
        report[model_name] = {}
        for dataset_name, dataset_root in datasets.items():
            print(f"evaluating {model_name} on {dataset_name}")
            report[model_name][dataset_name] = evaluate(
                model_path, dataset_root, args.conf, args.iou)
            print(json.dumps(report[model_name][dataset_name], ensure_ascii=False))
    args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False),
                           encoding="utf-8")
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
