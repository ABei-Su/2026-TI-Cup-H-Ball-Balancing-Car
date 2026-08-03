"""Add perspective/screen augmentations of the user's real steel-ball photo."""

from __future__ import annotations

import argparse
import os
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO

import generate_dataset_v4 as v4


W, H = v4.W, v4.H
REFERENCE = PROJECT / "tests" / "user_product_reference.png"
TEACHER = PROJECT / "runs" / "steel_ball_yolo11n_v4" / "weights" / "best.pt"


def load_real_photo() -> np.ndarray:
    page = cv2.imread(str(REFERENCE))
    if page is None:
        raise FileNotFoundError(REFERENCE)
    return page[145:475, 275:665].copy()


def teacher_boxes(photo: np.ndarray) -> np.ndarray:
    result = YOLO(str(TEACHER)).predict(
        photo, imgsz=640, conf=0.20, iou=0.65,
        max_det=200, verbose=False, device="cpu",
    )[0]
    selected = []
    for box in result.boxes.xyxy.cpu().numpy():
        x1, y1, x2, y2 = map(float, box)
        bw, bh = x2 - x1, y2 - y1
        ratio = bw / max(1.0, bh)
        if bw >= 3 and bh >= 3 and max(bw, bh) <= 100 and 0.45 <= ratio <= 2.20:
            selected.append((x1, y1, x2, y2))
    if len(selected) < 40:
        raise RuntimeError(f"Too few real teacher boxes: {len(selected)}")
    return np.asarray(selected, dtype=np.float32)


def ui_background(rng: np.random.Generator) -> np.ndarray:
    base = int(rng.integers(25, 235))
    img = np.full((H, W, 3), base, dtype=np.uint8)
    yy = np.linspace(-1, 1, H, dtype=np.float32)[:, None, None]
    xx = np.linspace(-1, 1, W, dtype=np.float32)[None, :, None]
    img = np.clip(img.astype(np.float32) +
                  yy * rng.uniform(-30, 30) +
                  xx * rng.uniform(-30, 30), 0, 255).astype(np.uint8)
    for _ in range(int(rng.integers(5, 22))):
        x1 = int(rng.integers(0, W - 4))
        y1 = int(rng.integers(0, H - 3))
        rw = int(rng.integers(4, min(85, W - x1) + 1))
        rh = int(rng.integers(2, min(28, H - y1) + 1))
        delta = int(rng.integers(-45, 46))
        color = tuple(int(np.clip(base + delta + rng.integers(-8, 9), 0, 255))
                      for _ in range(3))
        cv2.rectangle(img, (x1, y1), (x1 + rw, y1 + rh), color,
                      -1 if rng.random() < 0.35 else int(rng.integers(1, 3)))
    return img


def transform_sample(photo: np.ndarray, boxes: np.ndarray,
                     rng: np.random.Generator) -> tuple[np.ndarray, list[str]]:
    ph, pw = photo.shape[:2]
    dest_w = float(rng.uniform(260, 690))
    dest_h = dest_w * ph / pw * float(rng.uniform(0.84, 1.16))
    cx, cy = float(rng.uniform(-20, W + 20)), float(rng.uniform(-15, H + 15))
    x1, y1 = cx - dest_w / 2, cy - dest_h / 2
    x2, y2 = cx + dest_w / 2, cy + dest_h / 2
    jx, jy = dest_w * 0.09, dest_h * 0.09
    dst = np.asarray([
        (x1 + rng.uniform(-jx, jx), y1 + rng.uniform(-jy, jy)),
        (x2 + rng.uniform(-jx, jx), y1 + rng.uniform(-jy, jy)),
        (x2 + rng.uniform(-jx, jx), y2 + rng.uniform(-jy, jy)),
        (x1 + rng.uniform(-jx, jx), y2 + rng.uniform(-jy, jy)),
    ], dtype=np.float32)
    src = np.asarray(
        [(0, 0), (pw - 1, 0), (pw - 1, ph - 1), (0, ph - 1)],
        dtype=np.float32,
    )
    matrix = cv2.getPerspectiveTransform(src, dst)
    warped = cv2.warpPerspective(photo, matrix, (W, H))
    mask = cv2.warpPerspective(np.full((ph, pw), 255, np.uint8), matrix, (W, H))
    background = ui_background(rng)
    alpha = mask.astype(np.float32)[..., None] / 255.0
    image = np.clip(warped * alpha + background * (1.0 - alpha),
                    0, 255).astype(np.uint8)

    labels: list[str] = []
    for bx1, by1, bx2, by2 in boxes:
        corners = np.asarray(
            [[(bx1, by1), (bx2, by1), (bx2, by2), (bx1, by2)]],
            dtype=np.float32,
        )
        points = cv2.perspectiveTransform(corners, matrix)[0]
        tx1 = float(np.clip(points[:, 0].min(), 0, W - 1))
        ty1 = float(np.clip(points[:, 1].min(), 0, H - 1))
        tx2 = float(np.clip(points[:, 0].max(), 0, W - 1))
        ty2 = float(np.clip(points[:, 1].max(), 0, H - 1))
        bw, bh = tx2 - tx1, ty2 - ty1
        if bw < 2.0 or bh < 2.0:
            continue
        labels.append(
            f"0 {(tx1 + tx2) * 0.5 / W:.6f} "
            f"{(ty1 + ty2) * 0.5 / H:.6f} {bw / W:.6f} {bh / H:.6f}"
        )
    return v4.screen_degrade(image, rng), labels


def generate(output: Path, split: str, count: int, seed: int,
             photo: np.ndarray, boxes: np.ndarray) -> None:
    rng = np.random.default_rng(seed)
    image_dir = output / "images" / split
    label_dir = output / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    for index in range(count):
        image, labels = transform_sample(photo, boxes, rng)
        stem = f"realproduct_{index:05d}"
        cv2.imwrite(str(image_dir / f"{stem}.jpg"), image,
                    [cv2.IMWRITE_JPEG_QUALITY, 92])
        (label_dir / f"{stem}.txt").write_text(
            "\n".join(labels) + ("\n" if labels else ""), encoding="utf-8"
        )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path,
                        default=PROJECT / "datasets" / "steel_ball_synth_v6")
    parser.add_argument("--train", type=int, default=1200)
    parser.add_argument("--val", type=int, default=240)
    args = parser.parse_args()
    photo = load_real_photo()
    boxes = teacher_boxes(photo)
    generate(args.output, "train", args.train, 20250801, photo, boxes)
    generate(args.output, "val", args.val, 20250802, photo, boxes)
    print(f"teacher_boxes={len(boxes)}")
    print(f"output={args.output} train={args.train} val={args.val}")


if __name__ == "__main__":
    main()
