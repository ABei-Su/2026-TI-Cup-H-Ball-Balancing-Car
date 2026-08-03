"""Generate a clean one-class steel-ball dataset from audited real spheres.

V4 used automatically extracted circles. Some of those circles were actually
washers, nuts and ruler graphics, which made the deployed model fire on almost
everything. V7 only consumes the audited manifest and adds the user's no-ball
lab video as both a background source and a hard-negative source.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

import generate_dataset as v1
import generate_dataset_v2 as v2
import generate_dataset_v4 as v4


PROJECT = Path(__file__).resolve().parents[1]
W, H = v1.W, v1.H
CURATED = PROJECT / "datasets" / "curated_ball_cutouts_v7"
PRODUCT = PROJECT / "tests" / "user_product_reference.png"
NO_BALL_VIDEO = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07\ad955df52afbae109714f1c7b532a1fc.mp4"
)


def load_curated_cutouts() -> list[np.ndarray]:
    manifest = json.loads((CURATED / "curated.json").read_text(encoding="utf-8"))
    result: list[np.ndarray] = []
    for record in manifest:
        if not record.get("audited"):
            continue
        item = cv2.imread(str(CURATED / record["file"]), cv2.IMREAD_UNCHANGED)
        if item is not None and item.ndim == 3 and item.shape[2] == 4:
            result.append(item)
    if len(result) < 8:
        raise RuntimeError(f"Too few audited sphere cutouts: {len(result)}")
    return result


def load_no_ball_frames() -> list[np.ndarray]:
    cap = cv2.VideoCapture(str(NO_BALL_VIDEO))
    if not cap.isOpened():
        raise FileNotFoundError(NO_BALL_VIDEO)
    frame_count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    frames: list[np.ndarray] = []
    for index in np.linspace(0, max(0, frame_count - 1), 72, dtype=int):
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(index))
        ok, frame = cap.read()
        if ok:
            frames.append(frame)
    cap.release()
    if len(frames) < 20:
        raise RuntimeError(f"Too few readable no-ball frames: {len(frames)}")
    return frames


def load_ui_regions() -> list[np.ndarray]:
    page = cv2.imread(str(PRODUCT), cv2.IMREAD_COLOR)
    if page is None:
        return []
    # Controls, text and icons only. The product photograph is excluded.
    rectangles = (
        (700, 210, 1281, 1346),
        (720, 0, 1281, 250),
        (380, 520, 700, 1340),
        (0, 500, 115, 1340),
    )
    return [page[y1:y2, x1:x2] for x1, y1, x2, y2 in rectangles]


def crop_to_canvas(source: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """Random 4:3 crop with realistic exposure, blur and compression."""
    h, w = source.shape[:2]
    scale = float(rng.uniform(0.52, 1.0))
    crop_w = max(64, int(w * scale))
    crop_h = max(48, int(round(crop_w * H / W)))
    if crop_h > h:
        crop_h = max(48, int(h * scale))
        crop_w = max(64, int(round(crop_h * W / H)))
    crop_w, crop_h = min(w, crop_w), min(h, crop_h)
    x = int(rng.integers(0, max(1, w - crop_w + 1)))
    y = int(rng.integers(0, max(1, h - crop_h + 1)))
    crop = source[y:y + crop_h, x:x + crop_w]
    out = cv2.resize(crop, (W, H), interpolation=(
        cv2.INTER_AREA if crop.shape[1] > W else cv2.INTER_LINEAR))
    if rng.random() < 0.50:
        out = cv2.flip(out, 1)
    gains = np.asarray([
        rng.uniform(0.82, 1.18), rng.uniform(0.90, 1.10), rng.uniform(0.82, 1.18)
    ], dtype=np.float32)
    out = np.clip(out.astype(np.float32) * gains + rng.uniform(-18, 18),
                  0, 255).astype(np.uint8)
    if rng.random() < 0.38:
        out = cv2.GaussianBlur(out, (0, 0), rng.uniform(0.25, 1.05))
    if rng.random() < 0.46:
        quality = int(rng.integers(45, 92))
        ok, encoded = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if ok:
            out = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
    return out


def choose_radius(rng: np.random.Generator) -> int:
    """Wide scale distribution, including balls much larger than V4 allowed."""
    p = rng.random()
    if p < 0.30:
        return int(round(np.exp(rng.uniform(np.log(5.0), np.log(20.0)))))
    if p < 0.75:
        return int(round(np.exp(rng.uniform(np.log(20.0), np.log(78.0)))))
    return int(round(np.exp(rng.uniform(np.log(78.0), np.log(215.0)))))


def transform_real_ball(cutout: np.ndarray, radius: int,
                        rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    patch, alpha = v1.real_ball(cutout, radius, rng)
    gamma = float(rng.uniform(0.72, 1.35))
    patch = np.clip(255.0 * np.power(patch.astype(np.float32) / 255.0, gamma),
                    0, 255).astype(np.uint8)
    if rng.random() < 0.28:
        patch = cv2.GaussianBlur(patch, (0, 0), rng.uniform(0.25, 0.95))
    return patch, alpha


def finish_image(img: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    if rng.random() < 0.34:
        img = v4.screen_degrade(img, rng)
    elif rng.random() < 0.48:
        img = v2.degrade_v2(img, rng)
    else:
        img = v1.finish(img, rng)
    return img


def make_sample(rng: np.random.Generator, cutouts: list[np.ndarray],
                real_backgrounds: list[np.ndarray]
                ) -> tuple[np.ndarray, list[tuple[float, float, float, float]]]:
    if rng.random() < 0.74:
        source = real_backgrounds[int(rng.integers(len(real_backgrounds)))]
        img = crop_to_canvas(source, rng)
    else:
        img = v2.background_v2(rng)

    # The car usually sees no ball. Weight hard negatives strongly so monitors,
    # furniture, nuts, LEDs and round holes cannot steal the target.
    if rng.random() < 0.42:
        return finish_image(img, rng), []

    count = int(rng.choice([1, 1, 1, 1, 2, 2, 3, 4]))
    specs: list[tuple[int, int, int]] = []
    for _ in range(count):
        radius = choose_radius(rng)
        cx = int(rng.integers(-radius // 3, W + radius // 3))
        cy = int(rng.integers(-radius // 3, H + radius // 3))
        specs.append((cx, cy, radius))
    specs.sort(key=lambda item: item[2], reverse=True)

    boxes: list[tuple[float, float, float, float]] = []
    for cx, cy, radius in specs:
        v1.shadow(img, cx, cy, radius, rng)
        if rng.random() < 0.86:
            cutout = cutouts[int(rng.integers(len(cutouts)))]
            patch, alpha = transform_real_ball(cutout, radius, rng)
        else:
            patch, alpha = v1.procedural_ball(img, cx, cy, radius, rng)
        if rng.random() < 0.13:
            px = int(patch.shape[1] * rng.uniform(0.30, 0.70))
            py = int(patch.shape[0] * rng.uniform(0.30, 0.70))
            cv2.circle(patch, (px, py), max(1, radius // 12),
                       (10, int(rng.integers(5, 55)), 255), -1, cv2.LINE_AA)
        v1.paste_patch(img, patch, alpha, cx, cy)
        x1, y1 = max(0.0, cx - radius), max(0.0, cy - radius)
        x2, y2 = min(W - 1.0, cx + radius), min(H - 1.0, cy + radius)
        # Reject severely clipped objects whose visible shape is ambiguous.
        if x2 - x1 >= max(5.0, radius * 0.75) and y2 - y1 >= max(5.0, radius * 0.75):
            boxes.append((x1, y1, x2, y2))

    if boxes and rng.random() < 0.18:
        x1, y1, x2, y2 = boxes[int(rng.integers(len(boxes)))]
        colour = tuple(int(v) for v in rng.integers(20, 225, size=3))
        y = int(rng.uniform(y1, y2))
        cv2.line(img, (int(x1 - 15), y),
                 (int(x2 + 15), y + int(rng.integers(-7, 8))), colour,
                 max(1, int((y2 - y1) * rng.uniform(0.05, 0.14))), cv2.LINE_AA)
    return finish_image(img, rng), boxes


def write_split(root: Path, split: str, count: int, seed: int,
                cutouts: list[np.ndarray], backgrounds: list[np.ndarray]) -> None:
    image_dir, label_dir = root / "images" / split, root / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    objects = negatives = large = 0
    for index in range(count):
        image, boxes = make_sample(rng, cutouts, backgrounds)
        stem = f"{split}_{index:05d}"
        cv2.imwrite(str(image_dir / f"{stem}.jpg"), image,
                    [cv2.IMWRITE_JPEG_QUALITY, 91])
        labels = []
        for x1, y1, x2, y2 in boxes:
            labels.append(
                f"0 {(x1+x2)/(2*W):.6f} {(y1+y2)/(2*H):.6f} "
                f"{(x2-x1)/W:.6f} {(y2-y1)/H:.6f}"
            )
            large += int(max(x2 - x1, y2 - y1) >= 156)
        (label_dir / f"{stem}.txt").write_text("\n".join(labels), encoding="utf-8")
        objects += len(boxes)
        negatives += int(not boxes)
        if (index + 1) % 250 == 0 or index + 1 == count:
            print(f"{split}: {index + 1}/{count} objects={objects} "
                  f"negatives={negatives} large={large}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path,
                        default=PROJECT / "datasets" / "steel_ball_clean_v7")
    parser.add_argument("--train", type=int, default=5000)
    parser.add_argument("--val", type=int, default=900)
    parser.add_argument("--seed", type=int, default=20260725)
    args = parser.parse_args()
    cutouts = load_curated_cutouts()
    video_frames = load_no_ball_frames()
    ui_regions = load_ui_regions()
    # Keep validation backgrounds temporally separated from training.
    train_bg = video_frames[:52] + ui_regions * 5
    val_bg = video_frames[52:] + ui_regions
    print(f"audited_cutouts={len(cutouts)} train_bg={len(train_bg)} val_bg={len(val_bg)}")
    write_split(args.root, "train", args.train, args.seed, cutouts, train_bg)
    write_split(args.root, "val", args.val, args.seed + 101, cutouts, val_bg)
    print(f"dataset={args.root}")


if __name__ == "__main__":
    main()
