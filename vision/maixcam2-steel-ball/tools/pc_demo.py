"""Run the steel-ball detector on a PC image, video, or camera."""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import cv2
from ultralytics import YOLO


def parse_source(value: str):
    return int(value) if value.isdigit() else value


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default="artifacts/steel_ball_yolo11n_best.pt")
    parser.add_argument("--source", default="0", help="camera number, image, or video")
    parser.add_argument("--conf", type=float, default=0.20)
    parser.add_argument("--imgsz", type=int, default=320)
    parser.add_argument("--save", default="")
    args = parser.parse_args()

    model_path = Path(args.model)
    if not model_path.exists():
        raise FileNotFoundError(model_path)
    model = YOLO(str(model_path))
    device = "cpu" if model_path.suffix.lower() == ".onnx" else None
    inference_size = (256, 320) if model_path.suffix.lower() == ".onnx" else args.imgsz
    source = parse_source(args.source)

    if isinstance(source, str) and Path(source).suffix.lower() in {
        ".jpg", ".jpeg", ".png", ".bmp", ".webp"
    }:
        result = model.predict(source, imgsz=inference_size, conf=args.conf,
                               device=device, verbose=False)[0]
        annotated = result.plot()
        output = args.save or "steel_ball_prediction.jpg"
        cv2.imwrite(output, annotated)
        print(f"detections={len(result.boxes)} saved={output}")
        return

    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open source: {source}")
    writer = None
    previous = time.perf_counter()
    ema_fps = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        result = model.predict(frame, imgsz=inference_size, conf=args.conf,
                               device=device, verbose=False)[0]
        annotated = result.plot()
        now = time.perf_counter()
        fps = 1.0 / max(1e-6, now - previous)
        previous = now
        ema_fps = fps if ema_fps == 0 else 0.9 * ema_fps + 0.1 * fps
        cv2.putText(annotated, f"FPS {ema_fps:.1f}  balls {len(result.boxes)}",
                    (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)

        if args.save and writer is None:
            h, w = annotated.shape[:2]
            writer = cv2.VideoWriter(args.save, cv2.VideoWriter_fourcc(*"mp4v"),
                                     30.0, (w, h))
        if writer is not None:
            writer.write(annotated)
        cv2.imshow("steel ball detector - Q to exit", annotated)
        if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
            break

    cap.release()
    if writer is not None:
        writer.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
