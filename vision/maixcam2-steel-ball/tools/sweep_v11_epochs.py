"""Compare the four V11 hard-negative checkpoints against V10."""

from __future__ import annotations

import json
from pathlib import Path

from ultralytics import YOLO

from sweep_v10_epochs import PROJECT, VIDEOS, predictions, rate, read_frames


V10 = PROJECT / "runs" / "steel_ball_user_v10" / "weights" / "epoch9.pt"
V11 = PROJECT / "runs" / "steel_ball_user_v11" / "weights"
MODELS = {
    "v10_epoch10": V10,
    **{f"v11_epoch{epoch + 1:02d}": V11 / f"epoch{epoch}.pt" for epoch in range(4)},
}


def main() -> None:
    frames = {name: read_frames(path) for name, path in VIDEOS.items()}
    report = {}
    for model_name, path in MODELS.items():
        print(f"evaluate {model_name}", flush=True)
        model = YOLO(str(path))
        predicted = {name: predictions(model, values) for name, values in frames.items()}
        settings = {}
        for conf in (0.18, 0.20, 0.22, 0.24, 0.26, 0.28, 0.30, 0.32):
            for geometry in (False, True):
                key = f"c{conf:.2f}_{'geo' if geometry else 'raw'}"
                rates = {name: rate(items, conf, geometry)
                         for name, items in predicted.items()}
                rates["score"] = round(
                    rates["large"]["frame_rate"]
                    + 0.35 * rates["product"]["frame_rate"]
                    - 1.5 * rates["no_ball"]["frame_rate"], 4)
                settings[key] = rates
        report[model_name] = settings
        del model

    output = PROJECT / "tests" / "v11_epoch_video_sweep.json"
    output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    compact = {
        name: sorted(
            ({"setting": key, **value} for key, value in values.items()),
            key=lambda value: value["score"], reverse=True,
        )[:5]
        for name, values in report.items()
    }
    print(json.dumps(compact, indent=2))
    print(output)


if __name__ == "__main__":
    main()
