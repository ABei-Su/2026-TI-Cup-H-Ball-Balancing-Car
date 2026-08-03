"""Extract MaixCAM preview frames from the five phone-recorded test videos."""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

from maix_screen_roi import detect_preview_quad, warp_preview


PROJECT = Path(__file__).resolve().parents[1]
VIDEO_DIR = Path(
    "D:/电脑管家迁移文件/xwechat_files/wxid_y47m47ptx9d822_adf8/"
    "msg/video/2026-07"
)
VIDEOS = {
    "no_ball": VIDEO_DIR / "ad955df52afbae109714f1c7b532a1fc.mp4",
    "product": VIDEO_DIR / "aed1d653118d31929656516913c6f538.mp4",
    "large": VIDEO_DIR / "916413bfd632f7dbaf1206af6a0bc064.mp4",
    "new_1": VIDEO_DIR / "2903b8aff0c778beaebffde1060e1bc5.mp4",
    "new_2": VIDEO_DIR / "a27a7a904da98919114633a741422548.mp4",
}
OUTPUT = PROJECT / "tests" / "maix_screen_frames"


def perceptual_hash(image: np.ndarray) -> np.ndarray:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    small = cv2.resize(gray, (16, 16), interpolation=cv2.INTER_AREA)
    coefficients = cv2.dct(np.float32(small))[:8, :8]
    threshold = float(np.median(coefficients.reshape(-1)[1:]))
    return (coefficients > threshold).reshape(-1)


def main() -> None:
    report = {}
    for name, video_path in VIDEOS.items():
        destination = OUTPUT / name
        destination.mkdir(parents=True, exist_ok=True)
        cap = cv2.VideoCapture(str(video_path))
        if not cap.isOpened():
            raise FileNotFoundError(video_path)
        total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        fps = float(cap.get(cv2.CAP_PROP_FPS))
        previous = None
        hashes: list[np.ndarray] = []
        detected = saved = 0
        index = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            quad = detect_preview_quad(frame, previous)
            if quad is not None:
                previous = quad
                detected += 1
                preview = warp_preview(frame, quad)
                value = perceptual_hash(preview)
                # Keep temporal detail, but discard exact/near-exact phone frames.
                if not hashes or min(
                    int(np.count_nonzero(value != old)) for old in hashes[-24:]
                ) >= 2:
                    hashes.append(value)
                    cv2.imwrite(
                        str(destination / f"{name}_{index:04d}.jpg"),
                        preview,
                        [cv2.IMWRITE_JPEG_QUALITY, 95],
                    )
                    saved += 1
            index += 1
        cap.release()
        report[name] = {
            "video": str(video_path),
            "frames": total,
            "fps": fps,
            "preview_detected": detected,
            "preview_detection_rate": round(detected / max(1, total), 5),
            "unique_preview_frames": saved,
        }
    output = PROJECT / "tests" / "maix_screen_extract_report.json"
    output.write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(report, ensure_ascii=True, indent=2))
    print(output)


if __name__ == "__main__":
    main()
