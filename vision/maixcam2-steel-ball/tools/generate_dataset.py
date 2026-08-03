"""Generate a mixed real-texture/procedural YOLO dataset for 10 mm steel balls."""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
W, H = 640, 480


def random_background(rng: np.random.Generator) -> np.ndarray:
    """Competition-like floor/table scene with hard circular distractors."""
    yy, xx = np.mgrid[:H, :W]
    c0 = rng.integers(35, 225, size=3).astype(np.float32)
    c1 = rng.integers(25, 235, size=3).astype(np.float32)
    direction = rng.uniform(-1.0, 1.0) * xx / W + rng.uniform(-1.0, 1.0) * yy / H
    direction = (direction - direction.min()) / max(1e-6, float(direction.max() - direction.min()))
    img = c0[None, None, :] * (1.0 - direction[..., None]) + c1[None, None, :] * direction[..., None]
    noise_small = rng.normal(0, rng.uniform(5, 22), (30, 40, 3)).astype(np.float32)
    texture = cv2.resize(noise_small, (W, H), interpolation=cv2.INTER_CUBIC)
    img = np.clip(img + texture, 0, 255).astype(np.uint8)

    # Table edge / wall horizon and scattered wires or markings.
    if rng.random() < 0.65:
        horizon = int(rng.integers(80, 360))
        shade = tuple(int(v) for v in rng.integers(25, 225, size=3))
        overlay = img.copy()
        cv2.rectangle(overlay, (0, horizon), (W, H), shade, -1)
        img = cv2.addWeighted(img, rng.uniform(0.35, 0.72), overlay,
                              rng.uniform(0.28, 0.65), 0)
    for _ in range(int(rng.integers(5, 18))):
        color = tuple(int(v) for v in rng.integers(15, 240, size=3))
        p1 = (int(rng.integers(-100, W + 100)), int(rng.integers(-80, H + 80)))
        p2 = (int(rng.integers(-100, W + 100)), int(rng.integers(-80, H + 80)))
        cv2.line(img, p1, p2, color, int(rng.integers(1, 10)), cv2.LINE_AA)
    for _ in range(int(rng.integers(2, 10))):
        x, y = int(rng.integers(-60, W)), int(rng.integers(-50, H))
        rw, rh = int(rng.integers(20, 180)), int(rng.integers(12, 120))
        color = tuple(int(v) for v in rng.integers(15, 245, size=3))
        cv2.rectangle(img, (x, y), (x + rw, y + rh), color,
                      int(rng.choice([-1, -1, 1, 2])), cv2.LINE_AA)

    # Hard negatives: coins, screw heads, bearing rings, LEDs and dark holes.
    for _ in range(int(rng.integers(2, 11))):
        cx, cy = int(rng.integers(0, W)), int(rng.integers(0, H))
        radius = int(rng.integers(4, 38))
        kind = int(rng.integers(0, 5))
        if kind == 0:  # coin
            base = int(rng.integers(80, 205))
            cv2.circle(img, (cx, cy), radius, (base, base + int(rng.integers(-12, 13)), base), -1, cv2.LINE_AA)
            cv2.circle(img, (cx, cy), radius, (max(0, base - 35),) * 3, 2, cv2.LINE_AA)
        elif kind == 1:  # bearing / washer
            base = int(rng.integers(90, 220))
            cv2.circle(img, (cx, cy), radius, (base,) * 3, max(2, radius // 4), cv2.LINE_AA)
        elif kind == 2:  # screw head
            base = int(rng.integers(65, 205))
            cv2.circle(img, (cx, cy), radius, (base,) * 3, -1, cv2.LINE_AA)
            cv2.line(img, (cx - radius // 2, cy), (cx + radius // 2, cy), (30, 30, 30), max(1, radius // 5), cv2.LINE_AA)
        elif kind == 3:  # LED/specular point
            color = [int(v) for v in rng.integers(20, 230, size=3)]
            color[int(rng.integers(0, 3))] = 255
            cv2.circle(img, (cx, cy), radius, tuple(color), -1, cv2.LINE_AA)
        else:  # round hole
            cv2.circle(img, (cx, cy), radius, (int(rng.integers(5, 55)),) * 3, -1, cv2.LINE_AA)
    return img


def shadow(img: np.ndarray, cx: int, cy: int, radius: int,
           rng: np.random.Generator) -> None:
    layer = np.zeros((H, W), np.uint8)
    offset_x = int(rng.uniform(-0.30, 0.45) * radius)
    offset_y = int(rng.uniform(0.28, 0.70) * radius)
    axes = (max(2, int(radius * rng.uniform(0.72, 1.15))),
            max(1, int(radius * rng.uniform(0.16, 0.38))))
    cv2.ellipse(layer, (cx + offset_x, cy + offset_y), axes,
                rng.uniform(-18, 18), 0, 360, int(rng.integers(60, 155)), -1, cv2.LINE_AA)
    sigma = max(1.0, radius * rng.uniform(0.12, 0.28))
    layer = cv2.GaussianBlur(layer, (0, 0), sigma)
    alpha = layer.astype(np.float32)[..., None] / 255.0
    img[:] = np.clip(img.astype(np.float32) * (1.0 - 0.68 * alpha), 0, 255).astype(np.uint8)


def procedural_ball(background: np.ndarray, cx: int, cy: int, radius: int,
                    rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """Render a chrome sphere by reflecting the local background through normals."""
    size = 2 * radius + 5
    center = (size - 1) * 0.5
    yy, xx = np.mgrid[:size, :size].astype(np.float32)
    nx = (xx - center) / radius
    ny = (yy - center) / radius
    rr = nx * nx + ny * ny
    inside = rr <= 1.0
    nz = np.sqrt(np.clip(1.0 - rr, 0.0, 1.0))
    rx = 2.0 * nx * nz
    ry = 2.0 * ny * nz
    map_x = np.clip(cx + rx * radius * rng.uniform(1.6, 3.2), 0, W - 1).astype(np.float32)
    map_y = np.clip(cy + ry * radius * rng.uniform(1.5, 2.8), 0, H - 1).astype(np.float32)
    reflected = cv2.remap(background, map_x, map_y, cv2.INTER_LINEAR,
                          borderMode=cv2.BORDER_REFLECT)
    gray = cv2.cvtColor(reflected, cv2.COLOR_BGR2GRAY)
    reflected = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR).astype(np.float32)

    # Horizon band, Fresnel rim and two sharp softbox highlights.
    horizon = np.exp(-((ry - rng.uniform(-0.20, 0.28)) / rng.uniform(0.06, 0.18)) ** 2)
    reflected *= (0.72 + 0.40 * horizon[..., None])
    fresnel = np.power(np.clip(1.0 - nz, 0, 1), rng.uniform(0.45, 1.1))
    reflected *= (1.0 - rng.uniform(0.32, 0.62) * fresnel[..., None])
    for _ in range(2):
        hx, hy = rng.uniform(-0.55, 0.35), rng.uniform(-0.65, 0.15)
        sigma = rng.uniform(0.055, 0.18)
        highlight = np.exp(-((nx - hx) ** 2 + (ny - hy) ** 2) / (2 * sigma * sigma))
        reflected += highlight[..., None] * rng.uniform(100, 235)
    reflected += rng.normal(0, rng.uniform(1.0, 5.0), reflected.shape)
    reflected = np.clip(reflected, 0, 255).astype(np.uint8)

    edge = max(0.65, radius * 0.045)
    alpha = np.clip((1.0 - np.sqrt(rr)) * radius / edge + 0.5, 0, 1)
    alpha[~inside & (alpha < 0.01)] = 0
    return reflected, alpha.astype(np.float32)


def load_cutouts(root: Path) -> list[np.ndarray]:
    # Rank-00 is the strongest low-saturation/high-contrast sphere candidate
    # from each real photo; later Hough candidates often include washers.
    result = []
    for path in sorted(root.glob("*_00.png")):
        item = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        if item is not None and item.ndim == 3 and item.shape[2] == 4:
            result.append(item)
    return result


def real_ball(cutout: np.ndarray, radius: int,
              rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    size = 2 * radius + 5
    item = cv2.resize(cutout, (size, size), interpolation=(
        cv2.INTER_AREA if cutout.shape[0] > size else cv2.INTER_CUBIC))
    bgr = item[:, :, :3].astype(np.float32)
    bgr = np.clip(bgr * rng.uniform(0.72, 1.30) + rng.uniform(-18, 18), 0, 255)
    return bgr.astype(np.uint8), item[:, :, 3].astype(np.float32) / 255.0


def paste_patch(img: np.ndarray, patch: np.ndarray, alpha: np.ndarray,
                cx: int, cy: int) -> None:
    ph, pw = patch.shape[:2]
    x0, y0 = cx - pw // 2, cy - ph // 2
    x1, y1 = max(0, x0), max(0, y0)
    x2, y2 = min(W, x0 + pw), min(H, y0 + ph)
    if x2 <= x1 or y2 <= y1:
        return
    px1, py1 = x1 - x0, y1 - y0
    px2, py2 = px1 + x2 - x1, py1 + y2 - y1
    a = alpha[py1:py2, px1:px2, None]
    img[y1:y2, x1:x2] = np.clip(
        patch[py1:py2, px1:px2] * a + img[y1:y2, x1:x2] * (1.0 - a),
        0, 255).astype(np.uint8)


def finish(img: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    if rng.random() < 0.30:
        k = int(rng.choice([3, 5, 7]))
        img = cv2.GaussianBlur(img, (k, k), rng.uniform(0.25, 1.4))
    if rng.random() < 0.20:
        k = int(rng.integers(3, 10))
        kernel = np.zeros((k, k), np.float32)
        angle = rng.uniform(0, math.pi)
        p1 = (int((k - 1) * (0.5 - 0.5 * math.cos(angle))),
              int((k - 1) * (0.5 - 0.5 * math.sin(angle))))
        p2 = (k - 1 - p1[0], k - 1 - p1[1])
        cv2.line(kernel, p1, p2, 1.0, 1)
        kernel /= max(1e-6, float(kernel.sum()))
        img = cv2.filter2D(img, -1, kernel)
    img = np.clip(img.astype(np.float32) * rng.uniform(0.68, 1.32) +
                  rng.uniform(-28, 28), 0, 255).astype(np.uint8)
    if rng.random() < 0.22:
        noise = rng.normal(0, rng.uniform(2, 10), img.shape)
        img = np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    if rng.random() < 0.16:
        ok, encoded = cv2.imencode(".jpg", img,
                                  [cv2.IMWRITE_JPEG_QUALITY, int(rng.integers(38, 78))])
        if ok:
            img = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
    return img


def make_sample(rng: np.random.Generator,
                cutouts: list[np.ndarray]) -> tuple[np.ndarray, list[tuple[float, float, float, float]]]:
    img = random_background(rng)
    boxes: list[tuple[float, float, float, float]] = []
    if rng.random() < 0.14:  # hard-negative frame
        return finish(img, rng), boxes
    count = int(rng.choice([1, 1, 1, 2, 2, 3, 4]))
    placed: list[tuple[int, int, int]] = []
    for _ in range(count):
        # Log-uniform diameter: strong emphasis on 5-20 px objects at 320 input.
        radius = int(round(np.exp(rng.uniform(np.log(6), np.log(72)))))
        cx = int(rng.integers(-radius // 3, W + radius // 3))
        cy = int(rng.integers(-radius // 3, H + radius // 3))
        if any((cx - ox) ** 2 + (cy - oy) ** 2 < (0.58 * (radius + orad)) ** 2
               for ox, oy, orad in placed) and rng.random() < 0.68:
            continue
        shadow(img, cx, cy, radius, rng)
        if cutouts and rng.random() < 0.24:
            patch, alpha = real_ball(cutouts[int(rng.integers(0, len(cutouts)))], radius, rng)
        else:
            patch, alpha = procedural_ball(img, cx, cy, radius, rng)
        # The listed equipment includes a laser; sometimes add its red spot.
        if rng.random() < 0.16:
            px = int(patch.shape[1] * rng.uniform(0.30, 0.70))
            py = int(patch.shape[0] * rng.uniform(0.28, 0.70))
            cv2.circle(patch, (px, py), max(1, radius // 13), (20, 30, 255), -1, cv2.LINE_AA)
        paste_patch(img, patch, alpha, cx, cy)
        x1, y1 = max(0.0, cx - radius), max(0.0, cy - radius)
        x2, y2 = min(W - 1.0, cx + radius), min(H - 1.0, cy + radius)
        if x2 - x1 >= 5 and y2 - y1 >= 5:
            boxes.append((x1, y1, x2, y2))
            placed.append((cx, cy, radius))
    return finish(img, rng), boxes


def write_split(root: Path, split: str, count: int, seed: int,
                cutouts: list[np.ndarray]) -> None:
    image_dir, label_dir = root / "images" / split, root / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    for index in range(count):
        img, boxes = make_sample(rng, cutouts)
        stem = f"{split}_{index:05d}"
        cv2.imwrite(str(image_dir / f"{stem}.jpg"), img,
                    [cv2.IMWRITE_JPEG_QUALITY, 92])
        labels = []
        for x1, y1, x2, y2 in boxes:
            xc, yc = (x1 + x2) / (2 * W), (y1 + y2) / (2 * H)
            bw, bh = (x2 - x1) / W, (y2 - y1) / H
            labels.append(f"0 {xc:.6f} {yc:.6f} {bw:.6f} {bh:.6f}")
        (label_dir / f"{stem}.txt").write_text("\n".join(labels), encoding="utf-8")
        if (index + 1) % 100 == 0 or index + 1 == count:
            print(f"{split}: {index + 1}/{count}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path,
                        default=PROJECT / "datasets" / "steel_ball_synth")
    parser.add_argument("--cutouts", type=Path,
                        default=PROJECT / "datasets" / "ball_cutouts")
    parser.add_argument("--train", type=int, default=3000)
    parser.add_argument("--val", type=int, default=600)
    parser.add_argument("--seed", type=int, default=20260722)
    args = parser.parse_args()
    cutouts = load_cutouts(args.cutouts)
    print(f"real_texture_cutouts={len(cutouts)}")
    write_split(args.root, "train", args.train, args.seed, cutouts)
    write_split(args.root, "val", args.val, args.seed + 1, cutouts)
    print(f"dataset={args.root}")


if __name__ == "__main__":
    main()
