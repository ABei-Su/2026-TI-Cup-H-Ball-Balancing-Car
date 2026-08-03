"""Sweep deployment tracker on the selected V11 epoch-3 checkpoint."""

from __future__ import annotations

import json
from itertools import product

from ultralytics import YOLO

from simulate_v10_tracker import PROJECT, VIDEOS, predict, read_frames, simulate


MODEL = PROJECT / "runs" / "steel_ball_user_v11" / "weights" / "epoch2.pt"


def main() -> None:
    model = YOLO(str(MODEL))
    predictions = {
        name: predict(model, read_frames(path))
        for name, path in VIDEOS.items()
    }
    rows = []
    for acquire, hold, confirm, max_misses in product(
        (0.24, 0.26, 0.28, 0.30, 0.32, 0.34),
        (0.12, 0.15, 0.18, 0.20),
        (2, 3),
        (1, 2, 3),
    ):
        if hold >= acquire:
            continue
        rates = {
            name: simulate(items, acquire, hold, confirm, max_misses)
            for name, items in predictions.items()
        }
        score = (rates["large"]["output_frame_rate"]
                 + 0.35 * rates["product"]["output_frame_rate"]
                 - 1.8 * rates["no_ball"]["output_frame_rate"])
        rows.append({
            "acquire": acquire,
            "hold": hold,
            "confirm": confirm,
            "max_misses": max_misses,
            "score": round(score, 4),
            **rates,
        })
    rows.sort(key=lambda row: row["score"], reverse=True)
    output = PROJECT / "tests" / "v11_tracker_sweep.json"
    output.write_text(json.dumps(rows, indent=2), encoding="utf-8")
    print(json.dumps(rows[:20], indent=2))
    print(output)


if __name__ == "__main__":
    main()
