"""Recover and audit the MaixCAM preview in the V15 user test video."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

import cv2
import numpy as np

from maix_screen_roi import detect_preview_quad, warp_preview


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


MODEL = PROJECT / "runs" / "steel_ball_user_v14" / "weights" / "epoch0.pt"


def contact_sheet(images: list[np.ndarray], columns: int = 4) -> np.ndarray:
    if not images:
        raise ValueError("no images")
    height, width = images[0].shape[:2]
    rows = int(np.ceil(len(images) / columns))
    canvas = np.full((rows * height, columns * width, 3), 24, np.uint8)
    for index, image in enumerate(images):
        y = index // columns * height
        x = index % columns * width
        canvas[y:y + height, x:x + width] = image
    return canvas


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("video", type=Path)
    parser.add_argument("--output", type=Path,
                        default=PROJECT / "tests" / "v15_new_video")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    cap = cv2.VideoCapture(str(args.video))
    if not cap.isOpened():
        raise FileNotFoundError(args.video)
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps = float(cap.get(cv2.CAP_PROP_FPS))
    sample_indices = set(np.linspace(0, max(0, total - 1), 20, dtype=int))
    previous = None
    recovered: list[tuple[int, np.ndarray]] = []
    full_samples: list[np.ndarray] = []
    preview_samples: list[np.ndarray] = []
    quad_sizes = []
    sharpness = []
    index = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        quad = detect_preview_quad(frame, previous)
        if quad is not None:
            previous = quad
            width = 0.5 * (np.linalg.norm(quad[1] - quad[0]) +
                           np.linalg.norm(quad[2] - quad[3]))
            height = 0.5 * (np.linalg.norm(quad[3] - quad[0]) +
                            np.linalg.norm(quad[2] - quad[1]))
            quad_sizes.append((float(width), float(height)))
            preview = warp_preview(frame, quad)
            gray = cv2.cvtColor(preview, cv2.COLOR_BGR2GRAY)
            roi = gray[28:-8, 4:-4]
            sharpness.append(float(cv2.Laplacian(roi, cv2.CV_64F).var()))
            recovered.append((index, preview))
            if index in sample_indices:
                labelled = preview.copy()
                cv2.putText(labelled, f"frame {index}", (4, 250),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1,
                            cv2.LINE_AA)
                preview_samples.append(labelled)
        if index in sample_indices:
            small = cv2.resize(frame, (360, 640), interpolation=cv2.INTER_AREA)
            cv2.putText(small, f"frame {index}", (8, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 255, 255), 2,
                        cv2.LINE_AA)
            full_samples.append(small)
        index += 1
    cap.release()

    if full_samples:
        cv2.imwrite(str(args.output / "phone_contact.jpg"),
                    contact_sheet(full_samples, 5),
                    [cv2.IMWRITE_JPEG_QUALITY, 94])
    if preview_samples:
        cv2.imwrite(str(args.output / "preview_contact.jpg"),
                    contact_sheet(preview_samples, 5),
                    [cv2.IMWRITE_JPEG_QUALITY, 96])

    model = YOLO(str(MODEL))
    audit_samples = []
    detections = []
    for start in range(0, len(recovered), 48):
        chunk = recovered[start:start + 48]
        results = model.predict(
            [frame for _, frame in chunk], imgsz=(256, 320), conf=0.05,
            iou=0.50, max_det=50, batch=len(chunk), device=0, half=True,
            verbose=False,
        )
        for (frame_index, frame), result in zip(chunk, results):
            boxes = result.boxes.xyxy.cpu().numpy()
            scores = result.boxes.conf.cpu().numpy()
            selected = []
            for box, score in zip(boxes, scores):
                x1, y1, x2, y2 = map(float, box)
                w, h = x2 - x1, y2 - y1
                aspect = w / max(h, 1e-9)
                if (w >= 4 and h >= 4 and 1 / 1.62 <= aspect <= 1.62 and
                        max(w, h) <= 0.90 * 320 and
                        w * h <= 0.72 * 320 * 256):
                    selected.append((x1, y1, x2, y2, float(score)))
            strong = [item for item in selected if item[4] >= 0.50]
            if strong:
                detections.append({"frame": frame_index, "boxes": strong})

    # Show all high-confidence moments plus evenly spaced context.
    detected_indices = {item["frame"] for item in detections}
    context_indices = set(np.linspace(
        0, max(0, len(recovered) - 1), min(16, len(recovered)), dtype=int
    ))
    detected_positions = [
        position for position, (frame_index, _) in enumerate(recovered)
        if frame_index in detected_indices
    ]
    if len(detected_positions) > 28:
        detected_positions = [
            detected_positions[index] for index in np.linspace(
                0, len(detected_positions) - 1, 28, dtype=int
            )
        ]
    chosen_positions = sorted(context_indices | set(detected_positions))
    score_by_frame = {item["frame"]: item["boxes"] for item in detections}
    for position in chosen_positions:
        frame_index, frame = recovered[position]
        drawn = frame.copy()
        for x1, y1, x2, y2, score in score_by_frame.get(frame_index, []):
            cv2.rectangle(drawn, (round(x1), round(y1)),
                          (round(x2), round(y2)), (0, 0, 255), 2)
            cv2.putText(drawn, f"{score:.2f}", (round(x1), max(12, round(y1))),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 255), 1,
                        cv2.LINE_AA)
        cv2.putText(drawn, f"f{frame_index}", (4, 250),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1,
                    cv2.LINE_AA)
        audit_samples.append(drawn)
    if audit_samples:
        cv2.imwrite(str(args.output / "v14_detection_contact.jpg"),
                    contact_sheet(audit_samples, 5),
                    [cv2.IMWRITE_JPEG_QUALITY, 96])

    report = {
        "video": str(args.video),
        "frames": total,
        "fps": fps,
        "recovered_frames": len(recovered),
        "recovery_rate": len(recovered) / max(1, total),
        "phone_preview_width_median": (
            float(np.median([item[0] for item in quad_sizes]))
            if quad_sizes else None
        ),
        "phone_preview_height_median": (
            float(np.median([item[1] for item in quad_sizes]))
            if quad_sizes else None
        ),
        "laplacian_variance": {
            "median": float(np.median(sharpness)) if sharpness else None,
            "p10": float(np.percentile(sharpness, 10)) if sharpness else None,
            "p90": float(np.percentile(sharpness, 90)) if sharpness else None,
        },
        "frames_with_raw_conf_ge_050": len(detections),
        "raw_conf_ge_050_rate": len(detections) / max(1, len(recovered)),
        "detections": detections,
    }
    (args.output / "report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps({key: value for key, value in report.items()
                      if key != "detections"}, ensure_ascii=True, indent=2))


if __name__ == "__main__":
    main()
