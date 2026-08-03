from __future__ import annotations

import argparse
import os
import time
from pathlib import Path

import cv2
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO


def refine_center(frame: np.ndarray, xyxy: np.ndarray) -> tuple[int, int, bool]:
    h, w = frame.shape[:2]
    x1, y1, x2, y2 = [int(v) for v in xyxy]
    padx, pady = int((x2 - x1) * 0.12), int((y2 - y1) * 0.12)
    x1, y1, x2, y2 = max(0, x1 - padx), max(0, y1 - pady), min(w, x2 + padx), min(h, y2 + pady)
    roi = frame[y1:y2, x1:x2]
    if roi.size == 0:
        return (x1 + x2) // 2, (y1 + y2) // 2, False
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 55, 45), (14, 255, 255)) | cv2.inRange(hsv, (165, 45, 40), (180, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    centers = []
    weights = []
    area_roi = roi.shape[0] * roi.shape[1]
    for contour in contours:
        area = cv2.contourArea(contour)
        if len(contour) < 20 or area < max(15, area_roi * 0.001) or area > area_roi * 0.9:
            continue
        ellipse = cv2.fitEllipse(contour)
        (cx, cy), (a, b), _ = ellipse
        if min(a, b) < 5 or max(a, b) / max(1.0, min(a, b)) > 3.2:
            continue
        centers.append((cx, cy))
        weights.append(max(a, b))
    if len(centers) >= 3:
        # Under perspective, projected concentric circles do not have exactly the
        # same ellipse center. Center drift is approximately proportional to r^2;
        # the zero-radius intercept estimates the projected physical target center.
        points = np.asarray(centers, dtype=np.float32)
        radius2 = np.square(np.asarray(weights, dtype=np.float32))
        radius2 /= max(1.0, float(radius2.max()))
        design = np.column_stack((np.ones_like(radius2), radius2))
        coeff = np.linalg.lstsq(design, points, rcond=None)[0]
        residual = np.linalg.norm(points - design @ coeff, axis=1)
        limit = max(2.0, float(np.median(residual)) * 2.5)
        keep = residual <= limit
        if int(keep.sum()) >= 3:
            coeff = np.linalg.lstsq(design[keep], points[keep], rcond=None)[0]
        c = coeff[0]
        if 0 <= c[0] < roi.shape[1] and 0 <= c[1] < roi.shape[0]:
            return int(x1 + c[0]), int(y1 + c[1]), True
    if len(centers) >= 1:
        # Smallest ellipse has the least perspective-center bias.
        c = centers[int(np.argmin(weights))]
        return int(x1 + c[0]), int(y1 + c[1]), True
    return (x1 + x2) // 2, (y1 + y2) // 2, False


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("weights")
    parser.add_argument("--source", default="0", help="video/image path or camera index")
    parser.add_argument("--conf", type=float, default=0.35)
    args = parser.parse_args()
    model = YOLO(args.weights)
    source = int(args.source) if args.source.isdigit() else args.source
    cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        raise SystemExit(f"Cannot open {args.source}")
    smooth = None
    times = []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        start = time.perf_counter()
        result = model.predict(frame, imgsz=(256, 320), conf=args.conf, iou=0.45, verbose=False)[0]
        if len(result.boxes):
            idx = int(result.boxes.conf.argmax())
            box = result.boxes.xyxy[idx].cpu().numpy()
            center = np.array(refine_center(frame, box)[:2], dtype=np.float32)
            smooth = center if smooth is None else 0.62 * center + 0.38 * smooth
            c = tuple(np.rint(smooth).astype(int))
            cv2.rectangle(frame, tuple(box[:2].astype(int)), tuple(box[2:].astype(int)), (0, 255, 0), 2)
            cv2.drawMarker(frame, c, (0, 255, 255), cv2.MARKER_CROSS, 20, 2)
        dt = (time.perf_counter() - start) * 1000
        times.append(dt)
        times = times[-100:]
        cv2.putText(frame, f"{np.mean(times):.1f} ms  {1000/np.mean(times):.1f} FPS", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
        cv2.imshow("target", frame)
        if cv2.waitKey(1) & 0xFF in (27, ord("q")):
            break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
