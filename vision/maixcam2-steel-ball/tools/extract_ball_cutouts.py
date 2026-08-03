"""Extract reflective spherical texture cutouts from downloaded reference photos."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]


def candidate_score(img: np.ndarray, x: int, y: int, radius: int) -> float:
    h, w = img.shape[:2]
    yy, xx = np.ogrid[:h, :w]
    dist = np.sqrt((xx - x) ** 2 + (yy - y) ** 2)
    inside = dist <= radius * 0.82
    if int(inside.sum()) < 30:
        return -1e9
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    sat = float(np.median(hsv[:, :, 1][inside]))
    contrast = float(np.std(gray[inside]))
    bright = float(np.mean(gray[inside] > 205))
    dark = float(np.mean(gray[inside] < 75))
    # Polished steel is low-saturation but contains both sharp highlights and
    # dark environment reflections. Reject flat white discs and coloured balls.
    if sat > 88 or contrast < 18 or bright < 0.015 or dark < 0.008:
        return -1e9
    return contrast + 55.0 * min(bright, 0.20) + 35.0 * min(dark, 0.25) - 0.30 * sat


def circles(img: np.ndarray) -> list[tuple[int, int, int, float]]:
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    scale = min(1.0, 1000.0 / max(img.shape[:2]))
    work = cv2.resize(gray, None, fx=scale, fy=scale,
                      interpolation=cv2.INTER_AREA) if scale < 1 else gray
    blur = cv2.GaussianBlur(work, (7, 7), 1.4)
    found = cv2.HoughCircles(
        blur, cv2.HOUGH_GRADIENT, dp=1.15,
        minDist=max(12, int(min(work.shape[:2]) * 0.045)),
        param1=105, param2=22,
        minRadius=max(6, int(min(work.shape[:2]) * 0.015)),
        maxRadius=max(10, int(min(work.shape[:2]) * 0.32)),
    )
    result: list[tuple[int, int, int, float]] = []
    if found is None:
        return result
    for fx, fy, fr in np.rint(found[0]).astype(int):
        x, y, r = int(fx / scale), int(fy / scale), int(fr / scale)
        if x - r < 0 or y - r < 0 or x + r >= img.shape[1] or y + r >= img.shape[0]:
            continue
        score = candidate_score(img, x, y, r)
        if score > -1e8:
            result.append((x, y, r, score))
    result.sort(key=lambda item: item[3], reverse=True)
    return result


def make_cutout(img: np.ndarray, x: int, y: int, radius: int) -> np.ndarray:
    pad = max(2, int(radius * 0.08))
    r = radius + pad
    crop = img[y - r:y + r + 1, x - r:x + r + 1]
    size = crop.shape[0]
    yy, xx = np.mgrid[:size, :size]
    center = (size - 1) * 0.5
    distance = np.sqrt((xx - center) ** 2 + (yy - center) ** 2)
    edge = radius * 0.045 + 0.8
    alpha = np.clip((radius - distance) / edge + 0.5, 0.0, 1.0)
    rgba = cv2.cvtColor(crop, cv2.COLOR_BGR2BGRA)
    rgba[:, :, 3] = np.rint(alpha * 255).astype(np.uint8)
    return rgba


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path,
                        default=PROJECT / "datasets" / "web_sources")
    parser.add_argument("--output", type=Path,
                        default=PROJECT / "datasets" / "ball_cutouts")
    parser.add_argument("--per-image", type=int, default=4)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    records: list[dict] = []
    for source in sorted(args.input.glob("commons_*")):
        img = cv2.imread(str(source), cv2.IMREAD_COLOR)
        if img is None:
            continue
        selected = circles(img)[:args.per_image]
        for rank, (x, y, radius, score) in enumerate(selected):
            cutout = make_cutout(img, x, y, radius)
            name = f"{source.stem}_{rank:02d}.png"
            cv2.imwrite(str(args.output / name), cutout)
            records.append({
                "file": name,
                "source": source.name,
                "center": [x, y],
                "radius": radius,
                "score": round(score, 3),
            })
        print(f"{source.name}: {len(selected)} cutouts")
    (args.output / "cutouts.json").write_text(
        json.dumps(records, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"cutouts={len(records)} output={args.output}")


if __name__ == "__main__":
    main()
