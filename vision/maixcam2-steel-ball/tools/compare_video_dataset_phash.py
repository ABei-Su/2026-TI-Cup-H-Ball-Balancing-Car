"""Compare user videos with the unique real-labelled images using perceptual hashes."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
REAL = Path(r"training\钢球\extracted\real_784_labeled\dataset")
VIDEO_DIR = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07"
)
VIDEOS = {
    "video1_no_ball_lab": VIDEO_DIR / "ad955df52afbae109714f1c7b532a1fc.mp4",
    "video2_product_page": VIDEO_DIR / "aed1d653118d31929656516913c6f538.mp4",
    "video3_large_balls": VIDEO_DIR / "916413bfd632f7dbaf1206af6a0bc064.mp4",
}


def read_image(path: Path) -> np.ndarray:
    image = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise RuntimeError(f"cannot read {path}")
    return image


def exact_hash(image: np.ndarray) -> str:
    return hashlib.sha1(image.tobytes()).hexdigest()


def phash(image: np.ndarray) -> np.ndarray:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    gray = cv2.resize(gray, (32, 32), interpolation=cv2.INTER_AREA)
    coeff = cv2.dct(np.float32(gray))[:8, :8]
    threshold = float(np.median(coeff.flatten()[1:]))
    return (coeff > threshold).reshape(-1)


def main() -> None:
    unique: dict[str, tuple[Path, np.ndarray]] = {}
    for image_path in sorted((REAL / "images").iterdir()):
        if image_path.suffix.lower() not in {".jpg", ".jpeg", ".png", ".bmp", ".webp"}:
            continue
        image = read_image(image_path)
        unique.setdefault(exact_hash(image), (image_path, phash(image)))

    report = {"unique_real_images": len(unique), "videos": {}}
    references = list(unique.values())
    for name, path in VIDEOS.items():
        cap = cv2.VideoCapture(str(path))
        if not cap.isOpened():
            raise FileNotFoundError(path)
        rows = []
        frame_index = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            if frame_index % 15 == 0:
                query = phash(frame)
                distances = [int(np.count_nonzero(query != ref_hash)) for _, ref_hash in references]
                order = np.argsort(distances)[:3]
                rows.append({
                    "frame": frame_index,
                    "matches": [
                        {"distance": distances[int(i)], "file": references[int(i)][0].name}
                        for i in order
                    ],
                })
            frame_index += 1
        cap.release()
        best = min(rows, key=lambda row: row["matches"][0]["distance"])
        first_distances = [row["matches"][0]["distance"] for row in rows]
        report["videos"][name] = {
            "sampled_frames": len(rows),
            "minimum_distance": int(min(first_distances)),
            "median_distance": float(np.median(first_distances)),
            "best_match": best,
            "nearest_per_sample": rows,
        }

    output = PROJECT / "tests" / "video_dataset_phash.json"
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({
        name: {
            "min": item["minimum_distance"],
            "median": item["median_distance"],
            "best": item["best_match"],
        }
        for name, item in report["videos"].items()
    }, ensure_ascii=False, indent=2))
    print(output)


if __name__ == "__main__":
    main()
