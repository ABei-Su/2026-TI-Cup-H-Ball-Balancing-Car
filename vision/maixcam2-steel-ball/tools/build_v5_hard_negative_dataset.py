"""Build V5 by hard-linking V4 and adding real UI/device hard negatives."""

from __future__ import annotations

import argparse
import os
import shutil
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
SOURCE = PROJECT / "datasets" / "steel_ball_synth_v4"
DEFAULT_OUTPUT = PROJECT / "datasets" / "steel_ball_synth_v5"
PRODUCT = PROJECT / "tests" / "user_product_reference.png"
VIDEOS = (
    Path(r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8\msg\video\2026-07\d84ef7ed8b0ae8f164c8ded0b9e80f33.mp4"),
    Path(r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8\msg\video\2026-07\97ada9787e3f9b25da138d657d5120a1.mp4"),
)
W, H = 320, 256


def link_tree(source: Path, output: Path) -> None:
    for split in ("train", "val"):
        for kind in ("images", "labels"):
            src_dir = source / kind / split
            dst_dir = output / kind / split
            dst_dir.mkdir(parents=True, exist_ok=True)
            for src in src_dir.iterdir():
                dst = dst_dir / src.name
                if dst.exists():
                    continue
                try:
                    os.link(src, dst)
                except OSError:
                    shutil.copy2(src, dst)


def augment(crop: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    if crop.size == 0:
        raise ValueError("empty crop")
    if rng.random() < 0.35:
        crop = cv2.flip(crop, 1)
    scale = rng.uniform(0.82, 1.18)
    crop = cv2.resize(crop, None, fx=scale, fy=scale,
                      interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)
    h, w = crop.shape[:2]
    if w < W or h < H:
        crop = cv2.copyMakeBorder(
            crop, 0, max(0, H - h), 0, max(0, W - w),
            cv2.BORDER_REFLECT_101,
        )
        h, w = crop.shape[:2]
    x = int(rng.integers(0, max(1, w - W + 1)))
    y = int(rng.integers(0, max(1, h - H + 1)))
    out = crop[y:y + H, x:x + W].copy()
    gamma = rng.uniform(0.70, 1.45)
    out = np.clip(
        255.0 * np.power(out.astype(np.float32) / 255.0, gamma),
        0, 255,
    ).astype(np.uint8)
    if rng.random() < 0.55:
        sigma = rng.uniform(0.25, 1.15)
        out = cv2.GaussianBlur(out, (0, 0), sigma)
    if rng.random() < 0.55:
        quality = int(rng.integers(38, 91))
        ok, encoded = cv2.imencode(
            ".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, quality]
        )
        if ok:
            out = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
    return out


def product_sources() -> list[np.ndarray]:
    img = cv2.imread(str(PRODUCT))
    if img is None:
        raise FileNotFoundError(PRODUCT)
    # Safe page regions that contain controls/text but no steel-ball product image.
    rectangles = (
        (700, 210, 1281, 1346),
        (720, 0, 1281, 250),
        (380, 520, 700, 1340),
        (0, 500, 115, 1340),
    )
    return [img[y1:y2, x1:x2] for x1, y1, x2, y2 in rectangles]


def video_sources() -> list[np.ndarray]:
    sources: list[np.ndarray] = []
    for video in VIDEOS:
        cap = cv2.VideoCapture(str(video))
        if not cap.isOpened():
            continue
        count = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        for index in np.linspace(0, max(0, count - 1), 18, dtype=int):
            cap.set(cv2.CAP_PROP_POS_FRAMES, int(index))
            ok, frame = cap.read()
            if not ok:
                continue
            h, w = frame.shape[:2]
            # Bottom device/hand/keyboard area and thin side strips are target-free.
            sources.append(frame[int(h * 0.70):h, :])
            sources.append(frame[int(h * 0.52):h, :int(w * 0.23)])
            sources.append(frame[int(h * 0.55):h, int(w * 0.80):w])
        cap.release()
    return [src for src in sources if src.shape[0] >= 32 and src.shape[1] >= 32]


def write_negatives(output: Path, split: str, count: int,
                    rng: np.random.Generator,
                    sources: list[np.ndarray]) -> None:
    image_dir = output / "images" / split
    label_dir = output / "labels" / split
    for i in range(count):
        source = sources[int(rng.integers(0, len(sources)))]
        h, w = source.shape[:2]
        crop_w = int(rng.integers(max(80, min(w, W)), max(81, w + 1)))
        crop_h = int(round(crop_w * H / W))
        crop_h = min(h, max(64, crop_h))
        crop_w = min(w, max(80, crop_w))
        x = int(rng.integers(0, max(1, w - crop_w + 1)))
        y = int(rng.integers(0, max(1, h - crop_h + 1)))
        crop = source[y:y + crop_h, x:x + crop_w]
        out = augment(crop, rng)
        stem = f"hardneg_{i:05d}"
        cv2.imwrite(str(image_dir / f"{stem}.jpg"), out,
                    [cv2.IMWRITE_JPEG_QUALITY, 90])
        (label_dir / f"{stem}.txt").write_text("", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--train", type=int, default=1800)
    parser.add_argument("--val", type=int, default=300)
    parser.add_argument("--seed", type=int, default=20250723)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    output = args.output.resolve()
    link_tree(SOURCE, output)
    # Weight UI crops heavily: the current model's dominant real-world failure is
    # confusing small page controls/text blocks with distant shiny balls.
    sources = product_sources() * 20 + video_sources()
    if not sources:
        raise RuntimeError("No hard-negative sources available")
    rng = np.random.default_rng(args.seed)
    write_negatives(output, "train", args.train, rng, sources)
    write_negatives(output, "val", args.val, rng, sources)
    print(f"output={output}")
    print(f"sources={len(sources)} train_hardneg={args.train} val_hardneg={args.val}")


if __name__ == "__main__":
    main()
