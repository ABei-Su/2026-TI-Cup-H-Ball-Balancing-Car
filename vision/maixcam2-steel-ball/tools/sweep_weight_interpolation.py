"""Interpolate V4 and hard-negative-safe heads to find a deployment balance."""

from __future__ import annotations

import copy
import json
import os
from pathlib import Path

import torch


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


V4 = PROJECT / "runs" / "steel_ball_yolo11n_v4" / "weights" / "best.pt"
SAFE = PROJECT / "runs" / "steel_ball_yolo11n_v5_safe" / "weights" / "best.pt"
OUTPUT = PROJECT / "runs" / "interpolated_candidates"


def save_interpolated(alpha: float) -> Path:
    base_ckpt = torch.load(V4, map_location="cpu", weights_only=False)
    safe_ckpt = torch.load(SAFE, map_location="cpu", weights_only=False)
    base_model = base_ckpt["ema"].float()
    safe_state = safe_ckpt["ema"].float().state_dict()
    state = base_model.state_dict()
    for key, value in state.items():
        other = safe_state[key]
        if value.is_floating_point():
            value.mul_(1.0 - alpha).add_(other, alpha=alpha)
        else:
            value.copy_(other if alpha >= 0.5 else value)
    blended = copy.deepcopy(base_model).float()
    blended.load_state_dict(state)
    ckpt = dict(base_ckpt)
    ckpt["model"] = blended.half()
    ckpt["ema"] = None
    ckpt["optimizer"] = None
    ckpt["updates"] = 0
    OUTPUT.mkdir(parents=True, exist_ok=True)
    path = OUTPUT / f"v4_safe_a{int(round(alpha * 100)):02d}.pt"
    torch.save(ckpt, path)
    return path


def evaluate(path: Path) -> dict:
    detector = YOLO(str(path))
    product = PROJECT / "tests" / "user_product_reference.png"
    negatives = sorted(
        (PROJECT / "datasets" / "steel_ball_synth_v5" /
         "images" / "val").glob("hardneg_*.jpg")
    )[:120]
    report = {}
    for conf in (0.15, 0.20, 0.25, 0.30):
        product_count = len(detector.predict(
            str(product), imgsz=(256, 320), conf=conf, iou=0.65,
            max_det=200, verbose=False, device="cpu",
        )[0].boxes)
        results = detector.predict(
            [str(p) for p in negatives], imgsz=(256, 320),
            conf=conf, iou=0.65, max_det=50, batch=32,
            verbose=False, device="cpu",
        )
        counts = [len(result.boxes) for result in results]
        report[f"{conf:.2f}"] = {
            "product": product_count,
            "negative_images_with_fp": sum(count > 0 for count in counts),
            "negative_total_fp": sum(counts),
            "negative_images": len(counts),
        }
    return report


def main() -> None:
    report = {}
    for alpha in (0.15, 0.30, 0.45, 0.60, 0.75):
        path = save_interpolated(alpha)
        print(f"evaluating alpha={alpha:.2f}", flush=True)
        report[f"{alpha:.2f}"] = {"path": str(path), "metrics": evaluate(path)}
        print(report[f"{alpha:.2f}"]["metrics"], flush=True)
    output = PROJECT / "tests" / "weight_interpolation_sweep.json"
    output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"saved={output}")


if __name__ == "__main__":
    main()
