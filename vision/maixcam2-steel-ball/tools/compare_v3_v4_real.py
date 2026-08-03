"""Compare V3 and V4 detectors on frames extracted from the user's real videos."""

from __future__ import annotations

import json
import os
from pathlib import Path

import cv2


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def main() -> None:
    frame_dir = PROJECT / "tests" / "real_video_review"
    frames = sorted(
        path
        for path in frame_dir.glob("v[12]_*.jpg")
        if "contact" not in path.name
    )
    models = {
        "v3_320": (
            PROJECT / "runs" / "steel_ball_yolo11n_v3" / "weights" / "best.pt",
            320,
        ),
        "v4_640": (
            PROJECT / "runs" / "steel_ball_yolo11n_v4" / "weights" / "best.pt",
            640,
        ),
    }
    thresholds = (0.10, 0.15, 0.20, 0.25)
    report: dict[str, dict[str, dict[str, int]]] = {}
    output_dir = frame_dir / "v3_v4_predictions"
    output_dir.mkdir(parents=True, exist_ok=True)

    for model_name, (weights, imgsz) in models.items():
        detector = YOLO(str(weights))
        report[model_name] = {}
        for conf in thresholds:
            results = detector.predict(
                [str(path) for path in frames],
                imgsz=imgsz,
                conf=conf,
                iou=0.65,
                max_det=100,
                verbose=False,
                device="cpu",
            )
            key = f"{conf:.2f}"
            counts = {}
            for path, result in zip(frames, results):
                counts[path.name] = len(result.boxes)
                if conf == 0.15:
                    plotted = result.plot(labels=False, conf=False, line_width=2)
                    cv2.imwrite(
                        str(output_dir / f"{path.stem}_{model_name}.jpg"),
                        plotted,
                    )
            report[model_name][key] = counts

    output = PROJECT / "tests" / "v3_v4_real_video_counts.json"
    output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    print(f"saved={output}")


if __name__ == "__main__":
    main()
