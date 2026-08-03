"""Run the exported 640x480 ONNX through the exact deployment tracker."""

import json
import os
from pathlib import Path
import sys

import cv2

PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))
sys.path.insert(0, str(PROJECT / "deploy_maixcam2_v15"))
from control_core import TargetTracker
from evaluate_v15_video_models import recover
from ultralytics import YOLO

MODEL = PROJECT / "artifacts" / "steel_ball_yolo11_v15_640x480.onnx"
FRAME_ROOT = PROJECT / "tests" / "maix_screen_frames"
THRESHOLDS = (0.60, 0.61, 0.62, 0.63, 0.64, 0.65)


class Box:
    def __init__(self, xyxy, score):
        x1, y1, x2, y2 = map(float, xyxy)
        self.x, self.y = x1, y1
        self.w, self.h = x2 - x1, y2 - y1
        self.score = float(score)


def predict(model, images):
    records = []
    for image in images:
        native = cv2.resize(image, (640, 480),
                            interpolation=cv2.INTER_LINEAR)
        result = model.predict(
            native, imgsz=(480, 640), conf=0.05, iou=0.50,
            max_det=100, device="cpu", verbose=False)[0]
        boxes = result.boxes.xyxy.cpu().numpy()
        scores = result.boxes.conf.cpu().numpy()
        records.append([Box(box, score) for box, score in zip(boxes, scores)])
    return records


def summarize(records, threshold):
    tracker = TargetTracker(control_conf=threshold, confirm_frames=4)
    raw_active = verified_frames = lock_entries = 0
    max_verified_streak = verified_streak = max_candidate_hits = 0
    previous_verified = False
    max_score = 0.0
    verified_events = []
    for position, boxes in enumerate(records):
        if boxes:
            max_score = max(max_score, max(box.score for box in boxes))
        target, verified, _, _, strong_count = tracker.update(
            boxes, 640, 480)
        raw_active += int(strong_count > 0)
        verified_frames += int(verified)
        lock_entries += int(verified and not previous_verified)
        verified_streak = verified_streak + 1 if verified else 0
        max_verified_streak = max(max_verified_streak, verified_streak)
        max_candidate_hits = max(max_candidate_hits, tracker.candidate_hits)
        previous_verified = verified
        if verified:
            verified_events.append({
                "position": position,
                "box": [target.x, target.y, target.w, target.h],
                "score": target.score,
            })
    count = len(records)
    return {
        "frames": count,
        "raw_active_frames": raw_active,
        "raw_active_rate": raw_active / max(1, count),
        "verified_control_frames": verified_frames,
        "verified_control_rate": verified_frames / max(1, count),
        "lock_entries": lock_entries,
        "max_verified_streak": max_verified_streak,
        "max_candidate_hits": max_candidate_hits,
        "max_raw_score": max_score,
        "verified_events": verified_events,
    }


def main():
    model = YOLO(str(MODEL), task="detect")
    sets = {}
    for name in ("no_ball", "new_2", "product", "large", "new_1"):
        images = [cv2.imread(str(path))
                  for path in sorted((FRAME_ROOT / name).glob("*.jpg"))]
        sets[name] = predict(model, [image for image in images
                                    if image is not None])
        print("predicted", name, len(sets[name]), flush=True)

    recovered = recover()
    indices = [index for index, _ in recovered]
    direct_records = predict(model, [image for _, image in recovered])
    positive = [row for index, row in zip(indices, direct_records)
                if 0 <= index <= 260]
    holdout = [row for index, row in zip(indices, direct_records)
               if 353 <= index <= 389]

    report = {
        "model": str(MODEL),
        "input_shape": [640, 480],
        "tracker": {
            "confirm_frames": 4,
            "miss_policy": "drop lock immediately",
            "position_gate": "distance <= 0.60*max_diameter + 8px",
            "scale_gate": "<= 1.65",
        },
        "thresholds": {},
    }
    for threshold in THRESHOLDS:
        key = f"{threshold:.2f}"
        report["thresholds"][key] = {
            name: summarize(records, threshold)
            for name, records in sets.items()
        }
        report["thresholds"][key]["direct_video_positive"] = summarize(
            positive, threshold)
        report["thresholds"][key]["direct_video_holdout_no_ball"] = summarize(
            holdout, threshold)
        concise = {
            name: {
                "raw": values["raw_active_frames"],
                "control": values["verified_control_frames"],
                "locks": values["lock_entries"],
            }
            for name, values in report["thresholds"][key].items()
        }
        print(key, concise, flush=True)

    selected = report["thresholds"]["0.64"]
    gates = {
        "old_no_ball_zero_control": (
            selected["no_ball"]["verified_control_frames"] == 0),
        "new_no_ball_zero_control": (
            selected["new_2"]["verified_control_frames"] == 0),
        "independent_holdout_zero_control": (
            selected["direct_video_holdout_no_ball"]
            ["verified_control_frames"] == 0),
        "product_acquires": selected["product"]["lock_entries"] > 0,
        "large_ball_acquires": selected["large"]["lock_entries"] > 0,
        "direct_positive_acquires": (
            selected["direct_video_positive"]["lock_entries"] > 0),
    }
    report["selected_control_conf"] = 0.64
    report["acceptance"] = {**gates, "passed": all(gates.values())}
    destination = PROJECT / "tests" / "v15_deployment_regression.json"
    destination.write_text(json.dumps(report, ensure_ascii=False, indent=2),
                           encoding="utf-8")
    print(destination)
    if not report["acceptance"]["passed"]:
        raise SystemExit("V15 deployment regression failed")


if __name__ == "__main__":
    main()
