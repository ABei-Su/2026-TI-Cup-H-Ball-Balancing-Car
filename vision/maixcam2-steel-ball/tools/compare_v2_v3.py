"""Compare V2 and V3 on both validation sets over deployment thresholds."""

from __future__ import annotations

import json
from pathlib import Path

from compare_models import PROJECT, evaluate


def main() -> None:
    models = {
        "v2": PROJECT / "runs" / "steel_ball_yolo11n_v2" / "weights" / "best.pt",
        "v3": PROJECT / "runs" / "steel_ball_yolo11n_v3" / "weights" / "best.pt",
    }
    datasets = {
        "legacy": PROJECT / "datasets" / "steel_ball_synth",
        "hard": PROJECT / "datasets" / "steel_ball_synth_v2",
    }
    thresholds = (0.08, 0.10, 0.12, 0.15)
    report = {}
    for model_name, model_path in models.items():
        report[model_name] = {}
        for dataset_name, dataset_root in datasets.items():
            report[model_name][dataset_name] = {}
            for threshold in thresholds:
                print(f"{model_name} {dataset_name} conf={threshold:.2f}", flush=True)
                metrics = evaluate(model_path, dataset_root, threshold, 0.5)
                report[model_name][dataset_name][f"{threshold:.2f}"] = metrics
                print(
                    f"P={metrics['precision']:.4f} R={metrics['recall']:.4f} "
                    f"R<8={metrics['size_bins']['under_8px']['recall']:.4f} "
                    f"negFP={metrics['negative_images_with_fp']}/"
                    f"{metrics['negative_images']}",
                    flush=True,
                )
    output = PROJECT / "tests" / "v2_v3_threshold_sweep.json"
    output.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"saved={output}")


if __name__ == "__main__":
    main()
