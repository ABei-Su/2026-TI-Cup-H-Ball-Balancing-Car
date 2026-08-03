"""Add local crops around V10 false positives from the no-ball video."""

from __future__ import annotations

import json
import os
import shutil
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


SOURCE = PROJECT / "datasets" / "user_steelball_v10"
OUTPUT = PROJECT / "datasets" / "user_steelball_v11"
MODEL = PROJECT / "runs" / "steel_ball_user_v10" / "weights" / "epoch9.pt"
VIDEO = Path(
    r"D:\电脑管家迁移文件\xwechat_files\wxid_y47m47ptx9d822_adf8"
    r"\msg\video\2026-07\ad955df52afbae109714f1c7b532a1fc.mp4"
)


def link_tree() -> None:
    for split in ("train", "val"):
        for kind in ("images", "labels"):
            source_dir = SOURCE / kind / split
            output_dir = OUTPUT / kind / split
            output_dir.mkdir(parents=True, exist_ok=True)
            for source in source_dir.iterdir():
                destination = output_dir / source.name
                try:
                    os.link(source, destination)
                except OSError:
                    shutil.copy2(source, destination)


def phash(image: np.ndarray) -> np.ndarray:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    gray = cv2.resize(gray, (16, 16), interpolation=cv2.INTER_AREA)
    coeff = cv2.dct(np.float32(gray))[:8, :8]
    threshold = float(np.median(coeff.reshape(-1)[1:]))
    return (coeff > threshold).reshape(-1)


def sufficiently_new(value: np.ndarray, hashes: list[np.ndarray]) -> bool:
    return not hashes or min(int(np.count_nonzero(value != old)) for old in hashes) >= 4


def crop_context(frame: np.ndarray, box: np.ndarray, expansion: float) -> np.ndarray | None:
    height, width = frame.shape[:2]
    x1, y1, x2, y2 = map(float, box)
    cx, cy = (x1 + x2) * 0.5, (y1 + y2) * 0.5
    side = max(x2 - x1, y2 - y1) * expansion
    side = float(np.clip(side, 48, min(width, height)))
    xa = max(0, int(round(cx - side * 0.5)))
    ya = max(0, int(round(cy - side * 0.5)))
    xb = min(width, int(round(cx + side * 0.5)))
    yb = min(height, int(round(cy + side * 0.5)))
    if xb - xa < 32 or yb - ya < 32:
        return None
    return frame[ya:yb, xa:xb]


def main() -> None:
    if OUTPUT.exists():
        raise FileExistsError(f"refusing to overwrite {OUTPUT}")
    link_tree()
    model = YOLO(str(MODEL))
    cap = cv2.VideoCapture(str(VIDEO))
    frames = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frames.append(frame)
    cap.release()

    hashes: list[np.ndarray] = []
    saved = 0
    confidence_values = []
    for start in range(0, len(frames), 24):
        batch = frames[start:start + 24]
        results = model.predict(
            batch, imgsz=320, conf=0.16, iou=0.50, max_det=30,
            batch=len(batch), device=0, half=True, verbose=False,
        )
        for frame_index, (frame, result) in enumerate(zip(batch, results), start=start):
            boxes = result.boxes.xyxy.cpu().numpy()
            scores = result.boxes.conf.cpu().numpy()
            order = np.argsort(-scores)
            accepted = 0
            for index in order:
                score = float(scores[index])
                if score < 0.18 or accepted >= 3:
                    break
                box = boxes[index]
                bw, bh = float(box[2] - box[0]), float(box[3] - box[1])
                aspect = bw / max(bh, 1e-6)
                if not 0.55 <= aspect <= 1.82:
                    continue
                for expansion in (1.35, 2.0):
                    crop = crop_context(frame, box, expansion)
                    if crop is None:
                        continue
                    value = phash(crop)
                    if not sufficiently_new(value, hashes):
                        continue
                    hashes.append(value)
                    stem = f"fp_crop_{saved:04d}"
                    image_path = OUTPUT / "images" / "train" / f"{stem}.jpg"
                    ok, encoded = cv2.imencode(".jpg", crop, [cv2.IMWRITE_JPEG_QUALITY, 94])
                    if not ok:
                        continue
                    encoded.tofile(str(image_path))
                    (OUTPUT / "labels" / "train" / f"{stem}.txt").write_text(
                        "", encoding="utf-8")
                    confidence_values.append(score)
                    saved += 1
                accepted += 1

    report = {
        "false_positive_crops": saved,
        "source_video_frames": len(frames),
        "confidence_mean": round(float(np.mean(confidence_values)), 4)
        if confidence_values else 0,
        "train_total": len(list((OUTPUT / "images" / "train").iterdir())),
        "val_total": len(list((OUTPUT / "images" / "val").iterdir())),
    }
    path = PROJECT / "tests" / "user_dataset_v11_prepare.json"
    path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
