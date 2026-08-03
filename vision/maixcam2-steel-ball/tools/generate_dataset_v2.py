"""Generate a harder V2 dataset focused on tiny balls and metal distractors."""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import cv2
import numpy as np

import generate_dataset as v1


PROJECT = Path(__file__).resolve().parents[1]
W, H = v1.W, v1.H


def add_hard_distractors(img: np.ndarray, rng: np.random.Generator) -> None:
    """Add objects that are circular but should not be classified as steel balls."""
    for _ in range(int(rng.integers(4, 15))):
        cx, cy = int(rng.integers(-25, W + 25)), int(rng.integers(-25, H + 25))
        r = int(rng.integers(3, 46))
        kind = int(rng.integers(0, 7))
        base = int(rng.integers(45, 220))
        if kind == 0:  # washer with unmistakable hole
            cv2.circle(img, (cx, cy), r, (base,) * 3, -1, cv2.LINE_AA)
            cv2.circle(img, (cx, cy), max(2, int(r * rng.uniform(0.38, 0.66))),
                       (int(rng.integers(8, 65)),) * 3, -1, cv2.LINE_AA)
        elif kind == 1:  # slotted screw head
            cv2.circle(img, (cx, cy), r, (base,) * 3, -1, cv2.LINE_AA)
            width = max(1, r // 5)
            cv2.line(img, (cx - 3 * r // 5, cy), (cx + 3 * r // 5, cy),
                     (20, 20, 20), width, cv2.LINE_AA)
            if rng.random() < 0.5:
                cv2.line(img, (cx, cy - 3 * r // 5), (cx, cy + 3 * r // 5),
                         (20, 20, 20), width, cv2.LINE_AA)
        elif kind == 2:  # flat coin / metal disk
            tint = (base + int(rng.integers(-20, 20)), base,
                    min(255, base + int(rng.integers(0, 28))))
            cv2.circle(img, (cx, cy), r, tint, -1, cv2.LINE_AA)
            cv2.circle(img, (cx, cy), max(1, int(0.76 * r)),
                       (max(0, base - 25),) * 3, max(1, r // 10), cv2.LINE_AA)
        elif kind == 3:  # matte coloured plastic ball
            colour = tuple(int(x) for x in rng.integers(20, 235, size=3))
            cv2.circle(img, (cx, cy), r, colour, -1, cv2.LINE_AA)
            cv2.circle(img, (cx - r // 3, cy - r // 3), max(1, r // 7),
                       (235, 235, 235), -1, cv2.LINE_AA)
        elif kind == 4:  # dark circular hole
            cv2.circle(img, (cx, cy), r, (max(0, base - 70),) * 3, -1, cv2.LINE_AA)
            cv2.circle(img, (cx, cy), r, (min(255, base + 20),) * 3,
                       max(1, r // 7), cv2.LINE_AA)
        elif kind == 5:  # hex nut
            pts = []
            for k in range(6):
                a = math.pi / 6 + k * math.pi / 3
                pts.append((int(cx + r * math.cos(a)), int(cy + r * math.sin(a))))
            cv2.fillConvexPoly(img, np.asarray(pts, np.int32), (base,) * 3, cv2.LINE_AA)
            cv2.circle(img, (cx, cy), max(2, r // 2), (25, 25, 25), -1, cv2.LINE_AA)
        else:  # saturated LED / laser reflection
            colour = [int(x) for x in rng.integers(0, 90, size=3)]
            colour[int(rng.integers(0, 3))] = 255
            cv2.circle(img, (cx, cy), r, tuple(colour), -1, cv2.LINE_AA)
            if r > 5:
                cv2.circle(img, (cx - r // 3, cy - r // 3), max(1, r // 5),
                           (255, 255, 255), -1, cv2.LINE_AA)


def background_v2(rng: np.random.Generator) -> np.ndarray:
    img = v1.random_background(rng)
    add_hard_distractors(img, rng)
    # Perspective floor/table seams and partial device edges.
    if rng.random() < 0.55:
        vanishing = (int(rng.integers(W // 4, 3 * W // 4)), int(rng.integers(-80, H // 2)))
        for x in range(-W, 2 * W, int(rng.integers(55, 120))):
            cv2.line(img, (x, H), vanishing, tuple(int(v) for v in rng.integers(20, 210, 3)),
                     int(rng.integers(1, 4)), cv2.LINE_AA)
    return img


def degrade_v2(img: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    # Low-resolution optics / ISP simulation before V1 exposure, blur and JPEG.
    if rng.random() < 0.42:
        scale = float(rng.uniform(0.32, 0.82))
        small = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        img = cv2.resize(small, (W, H), interpolation=rng.choice([
            cv2.INTER_LINEAR, cv2.INTER_CUBIC, cv2.INTER_NEAREST]))
    if rng.random() < 0.30:  # nonuniform lighting / glare
        yy, xx = np.mgrid[:H, :W]
        gx, gy = rng.uniform(0, W), rng.uniform(0, H)
        sigma = rng.uniform(90, 340)
        glow = np.exp(-((xx - gx) ** 2 + (yy - gy) ** 2) / (2 * sigma * sigma))
        img = np.clip(img.astype(np.float32) + glow[..., None] * rng.uniform(-65, 95),
                      0, 255).astype(np.uint8)
    if rng.random() < 0.32:  # colour-temperature shift
        gains = np.asarray([rng.uniform(0.78, 1.22), rng.uniform(0.90, 1.10),
                            rng.uniform(0.78, 1.22)], np.float32)
        img = np.clip(img.astype(np.float32) * gains, 0, 255).astype(np.uint8)
    return v1.finish(img, rng)


def choose_radius(rng: np.random.Generator) -> int:
    # At 320 deployment input this becomes roughly 4-16 px diameter for 58%
    # of targets, directly attacking V1's sub-8-pixel recall weakness.
    p = rng.random()
    if p < 0.58:
        return int(round(np.exp(rng.uniform(np.log(4.5), np.log(17)))))
    if p < 0.90:
        return int(round(np.exp(rng.uniform(np.log(17), np.log(42)))))
    return int(round(np.exp(rng.uniform(np.log(42), np.log(78)))))


def make_sample(rng: np.random.Generator,
                cutouts: list[np.ndarray]) -> tuple[np.ndarray, list[tuple[float, float, float, float]]]:
    img = background_v2(rng)
    boxes: list[tuple[float, float, float, float]] = []
    if rng.random() < 0.22:
        return degrade_v2(img, rng), boxes

    count = int(rng.choice([1, 1, 1, 2, 2, 3, 3, 4, 5]))
    placed: list[tuple[int, int, int]] = []
    for _ in range(count):
        radius = choose_radius(rng)
        cx = int(rng.integers(-radius // 2, W + radius // 2))
        cy = int(rng.integers(-radius // 2, H + radius // 2))
        if any((cx - ox) ** 2 + (cy - oy) ** 2 < (0.50 * (radius + old_r)) ** 2
               for ox, oy, old_r in placed) and rng.random() < 0.60:
            continue
        v1.shadow(img, cx, cy, radius, rng)
        if cutouts and rng.random() < 0.36:
            patch, alpha = v1.real_ball(cutouts[int(rng.integers(len(cutouts)))], radius, rng)
        else:
            patch, alpha = v1.procedural_ball(img, cx, cy, radius, rng)
        if rng.random() < 0.22:
            px = int(patch.shape[1] * rng.uniform(0.25, 0.75))
            py = int(patch.shape[0] * rng.uniform(0.25, 0.75))
            cv2.circle(patch, (px, py), max(1, radius // 10),
                       (10, int(rng.integers(5, 65)), 255), -1, cv2.LINE_AA)
        v1.paste_patch(img, patch, alpha, cx, cy)

        x1, y1 = max(0.0, cx - radius), max(0.0, cy - radius)
        x2, y2 = min(W - 1.0, cx + radius), min(H - 1.0, cy + radius)
        if x2 - x1 >= 4 and y2 - y1 >= 4:
            boxes.append((x1, y1, x2, y2))
            placed.append((cx, cy, radius))

    # Partial occlusion after rendering; keep only moderate occlusion so full-box
    # labels remain meaningful for the detector.
    if boxes and rng.random() < 0.28:
        x1, y1, x2, y2 = boxes[int(rng.integers(len(boxes)))]
        colour = tuple(int(v) for v in rng.integers(15, 235, size=3))
        if rng.random() < 0.5:
            y = int(rng.uniform(y1, y2))
            cv2.line(img, (int(x1 - 20), y), (int(x2 + 20), y + int(rng.integers(-8, 9))),
                     colour, max(1, int((y2 - y1) * rng.uniform(0.08, 0.22))), cv2.LINE_AA)
        else:
            ox = int(rng.uniform(x1, (x1 + x2) / 2))
            oy = int(rng.uniform(y1, (y1 + y2) / 2))
            cv2.rectangle(img, (ox, oy),
                          (int(ox + (x2 - x1) * rng.uniform(0.18, 0.38)),
                           int(oy + (y2 - y1) * rng.uniform(0.18, 0.38))), colour, -1)
    return degrade_v2(img, rng), boxes


def write_split(root: Path, split: str, count: int, seed: int,
                cutouts: list[np.ndarray]) -> None:
    image_dir, label_dir = root / "images" / split, root / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    objects = negatives = 0
    for index in range(count):
        img, boxes = make_sample(rng, cutouts)
        stem = f"{split}_{index:05d}"
        cv2.imwrite(str(image_dir / f"{stem}.jpg"), img,
                    [cv2.IMWRITE_JPEG_QUALITY, 91])
        labels = []
        for x1, y1, x2, y2 in boxes:
            labels.append(
                f"0 {(x1+x2)/(2*W):.6f} {(y1+y2)/(2*H):.6f} "
                f"{(x2-x1)/W:.6f} {(y2-y1)/H:.6f}")
        (label_dir / f"{stem}.txt").write_text("\n".join(labels), encoding="utf-8")
        objects += len(boxes)
        negatives += int(not boxes)
        if (index + 1) % 250 == 0 or index + 1 == count:
            print(f"{split}: {index + 1}/{count} objects={objects} negatives={negatives}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path,
                        default=PROJECT / "datasets" / "steel_ball_synth_v2")
    parser.add_argument("--cutouts", type=Path,
                        default=PROJECT / "datasets" / "ball_cutouts")
    parser.add_argument("--train", type=int, default=5000)
    parser.add_argument("--val", type=int, default=1000)
    parser.add_argument("--seed", type=int, default=20260723)
    args = parser.parse_args()
    cutouts = v1.load_cutouts(args.cutouts)
    print(f"real_texture_cutouts={len(cutouts)}")
    write_split(args.root, "train", args.train, args.seed, cutouts)
    write_split(args.root, "val", args.val, args.seed + 101, cutouts)
    print(f"dataset={args.root}")


if __name__ == "__main__":
    main()
