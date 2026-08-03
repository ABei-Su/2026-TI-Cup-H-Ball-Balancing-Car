"""Short, low-LR fine-tuning from the supplied model to preserve large-ball recall."""

from __future__ import annotations

import os
from pathlib import Path


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO
import ultralytics.data.dataset as yolo_dataset


class SequentialPool:
    def __init__(self, *args, **kwargs):
        pass

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        return False

    def imap(self, function=None, iterable=None, **kwargs):
        function = function if function is not None else kwargs["func"]
        iterable = iterable if iterable is not None else kwargs["iterable"]
        return map(function, iterable)


def main() -> None:
    yolo_dataset.ThreadPool = SequentialPool
    weights = Path(r"training\钢球\steelball_yolo11n_640_best.pt")
    YOLO(str(weights)).train(
        data=str(PROJECT / "configs" / "steel_ball_user_v10.yaml"),
        epochs=10,
        imgsz=320,
        batch=48,
        device=0,
        workers=0,
        project=str(PROJECT / "runs"),
        name="steel_ball_user_v10",
        exist_ok=True,
        optimizer="AdamW",
        lr0=0.00006,
        lrf=0.20,
        momentum=0.92,
        weight_decay=0.0006,
        warmup_epochs=0.5,
        warmup_bias_lr=0.002,
        cos_lr=True,
        patience=10,
        box=8.0,
        cls=0.55,
        dfl=1.5,
        hsv_h=0.006,
        hsv_s=0.18,
        hsv_v=0.20,
        degrees=2.0,
        translate=0.035,
        scale=0.14,
        shear=0.3,
        perspective=0.00005,
        flipud=0.0,
        fliplr=0.5,
        mosaic=0.05,
        close_mosaic=3,
        mixup=0.0,
        erasing=0.03,
        max_det=300,
        cache=False,
        amp=True,
        seed=20260730,
        plots=True,
        save_period=1,
        verbose=True,
    )


if __name__ == "__main__":
    main()
