"""Fine-tune the 640px V15 student on completed labels and hard negatives."""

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


def main():
    # Avoid intermittent Windows multiprocessing deadlocks in label caching.
    yolo_dataset.ThreadPool = SequentialPool
    weights = Path(r"training\钢球\steelball_yolo11n_640_best.pt")
    YOLO(str(weights)).train(
        data=str(PROJECT / "configs" / "steel_ball_user_v15.yaml"),
        epochs=24,
        imgsz=640,
        batch=12,
        device=0,
        workers=0,
        project=str(PROJECT / "runs"),
        name="steel_ball_user_v15",
        exist_ok=False,
        optimizer="AdamW",
        lr0=0.00018,
        lrf=0.08,
        momentum=0.92,
        weight_decay=0.0008,
        warmup_epochs=1.0,
        warmup_bias_lr=0.02,
        cos_lr=True,
        patience=8,
        box=8.0,
        cls=1.15,
        dfl=1.5,
        hsv_h=0.008,
        hsv_s=0.18,
        hsv_v=0.22,
        degrees=3.0,
        translate=0.06,
        scale=0.28,
        shear=1.0,
        perspective=0.0002,
        flipud=0.10,
        fliplr=0.5,
        mosaic=0.25,
        close_mosaic=5,
        mixup=0.0,
        erasing=0.05,
        max_det=1200,
        cache=False,
        amp=True,
        seed=20260725,
        deterministic=True,
        plots=True,
        save_period=2,
        verbose=True,
    )


if __name__ == "__main__":
    main()
