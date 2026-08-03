"""Generate a procedural YOLO dataset for the red five-ring target.

The generator is deliberately dependency-light: OpenCV and NumPy only.
Synthetic images bootstrap training but are not a replacement for camera data.
"""

from __future__ import annotations

import argparse
import math
import random
from pathlib import Path

import cv2
import numpy as np


W, H = 640, 480
RING_COLOR = (35, 35, 205)  # BGR, faded print red rather than pure digital red


def background(rng: np.random.Generator) -> np.ndarray:
    base = rng.integers(55, 210, size=3, dtype=np.uint8)
    yy, xx = np.mgrid[0:H, 0:W]
    grad = ((xx / W) * rng.uniform(-45, 45) + (yy / H) * rng.uniform(-35, 35))[..., None]
    img = np.clip(base.astype(np.float32) + grad, 0, 255).astype(np.uint8)
    noise = rng.normal(0, rng.uniform(2, 12), img.shape).astype(np.float32)
    img = np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)

    # Background structure: tables, walls, cables, printed sheets and red distractors.
    for _ in range(int(rng.integers(8, 24))):
        color = tuple(int(x) for x in rng.integers(20, 240, size=3))
        p1 = (int(rng.integers(-80, W)), int(rng.integers(-80, H)))
        p2 = (int(rng.integers(0, W + 80)), int(rng.integers(0, H + 80)))
        if rng.random() < 0.55:
            cv2.line(img, p1, p2, color, int(rng.integers(1, 8)), cv2.LINE_AA)
        else:
            cv2.rectangle(img, p1, p2, color, int(rng.choice([-1, 1, 2, 3])), cv2.LINE_AA)
    for _ in range(int(rng.integers(0, 4))):
        c = (int(rng.integers(0, W)), int(rng.integers(0, H)))
        rad = int(rng.integers(8, 55))
        cv2.circle(img, c, rad, (int(rng.integers(0, 70)), int(rng.integers(0, 70)), int(rng.integers(130, 255))), int(rng.integers(1, 5)), cv2.LINE_AA)
    return img


def make_paper(rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """Return an A4-like paper patch and sampled outer-ring points."""
    pw, ph = 420, 594
    paper = np.full((ph, pw, 3), int(rng.integers(218, 256)), np.uint8)
    paper = np.clip(paper.astype(np.int16) + rng.normal(0, 2.0, paper.shape), 0, 255).astype(np.uint8)

    cx = pw // 2 + int(rng.integers(-8, 9))
    cy = int(rng.integers(205, 390))
    r_outer = 190
    red = tuple(int(np.clip(c + rng.integers(-18, 19), 0, 255)) for c in RING_COLOR)
    thickness = int(rng.integers(2, 5))
    for frac in (0.2, 0.4, 0.6, 0.8, 1.0):
        cv2.circle(paper, (cx, cy), int(round(r_outer * frac)), red, thickness, cv2.LINE_AA)
    cv2.circle(paper, (cx, cy), max(1, thickness // 2), red, -1, cv2.LINE_AA)

    # Sparse print artefacts outside the rings.
    if rng.random() < 0.45:
        cv2.putText(paper, "TI", (18, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (70, 70, 70), 1, cv2.LINE_AA)

    angles = np.linspace(0, 2 * math.pi, 96, endpoint=False)
    outer = np.column_stack([cx + r_outer * np.cos(angles), cy + r_outer * np.sin(angles)]).astype(np.float32)
    return paper, outer


def paste_target(img: np.ndarray, rng: np.random.Generator) -> tuple[np.ndarray, tuple[float, float, float, float]]:
    paper, outer = make_paper(rng)
    ph, pw = paper.shape[:2]
    src = np.float32([[0, 0], [pw - 1, 0], [pw - 1, ph - 1], [0, ph - 1]])

    # Whole paper height can exceed the image, matching close-range camera views.
    scale = float(np.exp(rng.uniform(np.log(0.18), np.log(1.05))))
    out_w, out_h = pw * scale, ph * scale
    cx = float(rng.uniform(-0.08 * W, 1.08 * W))
    cy = float(rng.uniform(-0.08 * H, 1.08 * H))
    skew = min(out_w, out_h) * float(rng.uniform(0.01, 0.16))
    dst = np.float32([
        [cx - out_w / 2 + rng.uniform(-skew, skew), cy - out_h / 2 + rng.uniform(-skew, skew)],
        [cx + out_w / 2 + rng.uniform(-skew, skew), cy - out_h / 2 + rng.uniform(-skew, skew)],
        [cx + out_w / 2 + rng.uniform(-skew, skew), cy + out_h / 2 + rng.uniform(-skew, skew)],
        [cx - out_w / 2 + rng.uniform(-skew, skew), cy + out_h / 2 + rng.uniform(-skew, skew)],
    ])
    hom = cv2.getPerspectiveTransform(src, dst)
    warped = cv2.warpPerspective(paper, hom, (W, H), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0))
    mask = cv2.warpPerspective(np.full((ph, pw), 255, np.uint8), hom, (W, H), flags=cv2.INTER_LINEAR)
    alpha = (mask.astype(np.float32) / 255.0)[..., None]
    img = np.clip(warped * alpha + img * (1.0 - alpha), 0, 255).astype(np.uint8)

    pts = cv2.perspectiveTransform(outer[None, :, :], hom)[0]
    x1, y1 = pts.min(axis=0)
    x2, y2 = pts.max(axis=0)
    x1, y1 = max(0.0, float(x1)), max(0.0, float(y1))
    x2, y2 = min(W - 1.0, float(x2)), min(H - 1.0, float(y2))
    return img, (x1, y1, x2, y2)


def augment_finish(img: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    if rng.random() < 0.35:
        k = int(rng.choice([3, 5, 7]))
        img = cv2.GaussianBlur(img, (k, k), rng.uniform(0.3, 1.6))
    if rng.random() < 0.25:
        # Directional motion blur.
        k = int(rng.integers(3, 10))
        kernel = np.zeros((k, k), np.float32)
        if rng.random() < 0.5:
            kernel[k // 2, :] = 1.0 / k
        else:
            kernel[:, k // 2] = 1.0 / k
        img = cv2.filter2D(img, -1, kernel)
    gain = float(rng.uniform(0.72, 1.28))
    bias = float(rng.uniform(-24, 24))
    img = np.clip(img.astype(np.float32) * gain + bias, 0, 255).astype(np.uint8)
    if rng.random() < 0.12:
        q = int(rng.integers(35, 75))
        ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])
        if ok:
            img = cv2.imdecode(enc, cv2.IMREAD_COLOR)
    return img


def valid_box(box: tuple[float, float, float, float]) -> bool:
    x1, y1, x2, y2 = box
    return x2 - x1 >= 10 and y2 - y1 >= 10


def write_split(root: Path, split: str, count: int, seed: int) -> None:
    image_dir = root / "images" / split
    label_dir = root / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)

    for idx in range(count):
        img = background(rng)
        boxes: list[tuple[float, float, float, float]] = []
        if rng.random() > 0.10:  # 10% hard-negative images
            for _ in range(1 if rng.random() < 0.98 else 2):
                img, box = paste_target(img, rng)
                if valid_box(box):
                    boxes.append(box)
        img = augment_finish(img, rng)
        name = f"{split}_{idx:05d}"
        cv2.imwrite(str(image_dir / f"{name}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
        lines = []
        for x1, y1, x2, y2 in boxes:
            xc, yc = (x1 + x2) / (2 * W), (y1 + y2) / (2 * H)
            bw, bh = (x2 - x1) / W, (y2 - y1) / H
            lines.append(f"0 {xc:.6f} {yc:.6f} {bw:.6f} {bh:.6f}")
        (label_dir / f"{name}.txt").write_text("\n".join(lines), encoding="utf-8")
        if (idx + 1) % 100 == 0 or idx + 1 == count:
            print(f"{split}: {idx + 1}/{count}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1] / "datasets" / "target_synth")
    parser.add_argument("--train", type=int, default=1800)
    parser.add_argument("--val", type=int, default=300)
    parser.add_argument("--seed", type=int, default=2025)
    args = parser.parse_args()
    random.seed(args.seed)
    write_split(args.root, "train", args.train, args.seed)
    write_split(args.root, "val", args.val, args.seed + 1)
    print(f"dataset: {args.root}")


if __name__ == "__main__":
    main()
