"""Extract only manually selected, dominant real spheres from Commons photos."""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
INPUT = PROJECT / "datasets" / "web_sources"
OUTPUT = PROJECT / "datasets" / "curated_ball_cutouts_v7"

# One audited annotation per image. Automatic Hough extraction previously
# selected washers, nuts and ruler graphics and taught the detector the wrong
# class. Keep this list explicit: every entry has been checked visually.
MANUAL_SPHERES = {
    "commons_001_Ballbearingwasher.jpg": (348, 159, 132),
    "commons_002_Ballbearingtouchingplexiglass.jpg": (256, 160, 140),
    "commons_003_Ballbearingnuts.jpg": (280, 156, 150),
    "commons_004_Ballbearingnutsfavorsside.jpg": (379, 163, 135),
    "commons_006_Ballbearingwshersoneside.jpg": (340, 120, 118),
    "commons_010_BEARING_BALL_-_NARA_-_17445823.jpg": (640, 490, 405),
    "commons_013_Silicon_nitride_Si3N4_bearing_ball_20_mm_G28.jpg": (564, 591, 143),
    "commons_014_Silicon_nitride_Si3N4_bearing_ball_10_mm_G10.jpg": (503, 640, 82),
    "commons_015_Silicon_nitride_Si3N4_bearing_ball_6_mm_G10.jpg": (466, 664, 52),
    "commons_016_Shiny_steel_ball.png": (640, 610, 555),
    "commons_018_Silicon_nitride_Si3N4_bearing_ball_20_mm_G28_cropped_.jpg": (679, 433, 373),
}


def make_safe_cutout(img, x: int, y: int, radius: int):
    x1, y1 = max(0, x - radius), max(0, y - radius)
    x2, y2 = min(img.shape[1], x + radius + 1), min(img.shape[0], y + radius + 1)
    crop = img[y1:y2, x1:x2]
    yy, xx = np.mgrid[y1:y2, x1:x2]
    distance = np.sqrt((xx - x) ** 2 + (yy - y) ** 2)
    edge = radius * 0.045 + 0.8
    alpha = np.clip((radius - distance) / edge + 0.5, 0.0, 1.0)
    rgba = cv2.cvtColor(crop, cv2.COLOR_BGR2BGRA)
    rgba[:, :, 3] = np.rint(alpha * 255).astype(np.uint8)
    return rgba


def main() -> None:
    OUTPUT.mkdir(parents=True, exist_ok=True)
    records = []
    for filename, (x, y, radius) in MANUAL_SPHERES.items():
        source = INPUT / filename
        if not source.exists():
            print(f"skip missing: {source.name}")
            continue
        img = cv2.imread(str(source), cv2.IMREAD_COLOR)
        if img is None:
            print(f"skip unreadable: {source.name}")
            continue
        if (
            radius < 4
            or x - radius < 0
            or y - radius < 0
            or x + radius >= img.shape[1]
            or y + radius >= img.shape[0]
        ):
            print(f"skip invalid annotation: {source.name}")
            continue
        cutout = make_safe_cutout(img, x, y, radius)
        name = f"{source.stem}_sphere.png"
        cv2.imwrite(str(OUTPUT / name), cutout)
        records.append({
            "file": name,
            "source": source.name,
            "center": [x, y],
            "radius": radius,
            "audited": True,
        })
        print(f"{source.name}: center=({x},{y}) r={radius}")
    (OUTPUT / "curated.json").write_text(
        json.dumps(records, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(f"curated={len(records)} output={OUTPUT}")


if __name__ == "__main__":
    main()
