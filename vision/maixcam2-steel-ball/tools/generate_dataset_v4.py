"""Generate V4 data for dense, overlapping and screen-view steel balls."""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np

import generate_dataset as v1
import generate_dataset_v2 as v2


PROJECT = Path(__file__).resolve().parents[1]
W, H = v1.W, v1.H


def choose_count(rng: np.random.Generator) -> int:
    p = rng.random()
    if p < 0.16:
        return 0
    if p < 0.48:
        return int(rng.integers(1, 6))
    if p < 0.78:
        return int(rng.integers(6, 15))
    return int(rng.integers(15, 31))


def choose_radius(rng: np.random.Generator, dense: bool) -> int:
    p = rng.random()
    if dense:
        if p < 0.58:
            return int(round(np.exp(rng.uniform(np.log(4.0), np.log(13.0)))))
        if p < 0.92:
            return int(round(np.exp(rng.uniform(np.log(13.0), np.log(31.0)))))
        return int(round(np.exp(rng.uniform(np.log(31.0), np.log(58.0)))))
    return v2.choose_radius(rng)


def screen_degrade(img: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """Approximate monitor/phone display, ISP sharpening and recompression."""
    out = img.astype(np.float32)
    if rng.random() < 0.46:
        yy, xx = np.mgrid[:H, :W]
        freq = rng.uniform(0.12, 0.42)
        phase = rng.uniform(0, 2 * np.pi)
        stripes = np.sin((xx * rng.uniform(0.2, 1.0) + yy) * freq + phase)
        out += stripes[..., None] * rng.uniform(2.0, 11.0)
    if rng.random() < 0.42:
        gamma = rng.uniform(0.72, 1.45)
        out = 255.0 * np.power(np.clip(out, 0, 255) / 255.0, gamma)
    out = np.clip(out, 0, 255).astype(np.uint8)
    if rng.random() < 0.38:
        blur = cv2.GaussianBlur(out, (0, 0), rng.uniform(0.35, 1.15))
        out = cv2.addWeighted(out, rng.uniform(1.15, 1.55), blur,
                              rng.uniform(-0.55, -0.15), 0)
    if rng.random() < 0.55:
        quality = int(rng.integers(45, 91))
        ok, encoded = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if ok:
            out = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
    return out


def candidate_position(rng: np.random.Generator, radius: int,
                       cluster: tuple[float, float, float] | None) -> tuple[int, int]:
    if cluster is None:
        return (int(rng.integers(-radius // 3, W + radius // 3)),
                int(rng.integers(-radius // 3, H + radius // 3)))
    mx, my, spread = cluster
    return (int(round(rng.normal(mx, spread))), int(round(rng.normal(my, spread))))


def make_sample(rng: np.random.Generator,
                cutouts: list[np.ndarray]) -> tuple[np.ndarray, list[tuple[float, float, float, float]]]:
    img = v2.background_v2(rng)
    count = choose_count(rng)
    if count == 0:
        return screen_degrade(v2.degrade_v2(img, rng), rng), []

    dense = count >= 6
    clusters: list[tuple[float, float, float]] = []
    if dense:
        for _ in range(int(rng.integers(1, 4))):
            clusters.append((float(rng.integers(80, W - 80)),
                             float(rng.integers(70, H - 70)),
                             float(rng.uniform(32, 105))))

    specs: list[tuple[int, int, int]] = []
    for i in range(count):
        radius = choose_radius(rng, dense)
        cluster = clusters[i % len(clusters)] if clusters and rng.random() < 0.90 else None
        cx, cy = candidate_position(rng, radius, cluster)
        cx = int(np.clip(cx, -radius // 3, W + radius // 3))
        cy = int(np.clip(cy, -radius // 3, H + radius // 3))
        specs.append((cx, cy, radius))

    # Large balls first, small foreground balls last, producing realistic overlap.
    specs.sort(key=lambda item: item[2], reverse=True)
    boxes: list[tuple[float, float, float, float]] = []
    for cx, cy, radius in specs:
        v1.shadow(img, cx, cy, radius, rng)
        if cutouts and rng.random() < 0.48:
            patch, alpha = v1.real_ball(cutouts[int(rng.integers(len(cutouts)))], radius, rng)
        else:
            patch, alpha = v1.procedural_ball(img, cx, cy, radius, rng)
        if rng.random() < 0.12:
            px = int(patch.shape[1] * rng.uniform(0.25, 0.75))
            py = int(patch.shape[0] * rng.uniform(0.25, 0.75))
            cv2.circle(patch, (px, py), max(1, radius // 12),
                       (15, int(rng.integers(5, 60)), 255), -1, cv2.LINE_AA)
        v1.paste_patch(img, patch, alpha, cx, cy)
        x1, y1 = max(0.0, cx - radius), max(0.0, cy - radius)
        x2, y2 = min(W - 1.0, cx + radius), min(H - 1.0, cy + radius)
        if x2 - x1 >= 4 and y2 - y1 >= 4:
            boxes.append((x1, y1, x2, y2))

    if boxes and rng.random() < 0.20:
        x1, y1, x2, y2 = boxes[int(rng.integers(len(boxes)))]
        colour = tuple(int(v) for v in rng.integers(20, 220, size=3))
        cv2.line(img, (int(x1 - 25), int((y1 + y2) / 2)),
                 (int(x2 + 25), int((y1 + y2) / 2 + rng.integers(-8, 9))),
                 colour, max(1, int((y2 - y1) * rng.uniform(0.08, 0.20))), cv2.LINE_AA)

    return screen_degrade(v2.degrade_v2(img, rng), rng), boxes


def write_split(root: Path, split: str, count: int, seed: int,
                cutouts: list[np.ndarray]) -> None:
    image_dir, label_dir = root / "images" / split, root / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    objects = negatives = dense = 0
    for index in range(count):
        img, boxes = make_sample(rng, cutouts)
        stem = f"{split}_{index:05d}"
        cv2.imwrite(str(image_dir / f"{stem}.jpg"), img,
                    [cv2.IMWRITE_JPEG_QUALITY, 91])
        labels = [
            f"0 {(x1+x2)/(2*W):.6f} {(y1+y2)/(2*H):.6f} "
            f"{(x2-x1)/W:.6f} {(y2-y1)/H:.6f}"
            for x1, y1, x2, y2 in boxes
        ]
        (label_dir / f"{stem}.txt").write_text("\n".join(labels), encoding="utf-8")
        objects += len(boxes)
        negatives += int(not boxes)
        dense += int(len(boxes) >= 8)
        if (index + 1) % 250 == 0 or index + 1 == count:
            print(f"{split}: {index + 1}/{count} objects={objects} "
                  f"negatives={negatives} dense={dense}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path,
                        default=PROJECT / "datasets" / "steel_ball_synth_v4")
    parser.add_argument("--cutouts", type=Path,
                        default=PROJECT / "datasets" / "ball_cutouts")
    parser.add_argument("--train", type=int, default=5000)
    parser.add_argument("--val", type=int, default=1000)
    parser.add_argument("--seed", type=int, default=20260724)
    args = parser.parse_args()
    cutouts = v1.load_cutouts(args.cutouts)
    print(f"real_texture_cutouts={len(cutouts)}")
    write_split(args.root, "train", args.train, args.seed, cutouts)
    write_split(args.root, "val", args.val, args.seed + 101, cutouts)
    print(f"dataset={args.root}")


if __name__ == "__main__":
    main()
