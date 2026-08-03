"""Fine-tune V8 with large-ball focused crops and balanced hard negatives."""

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
    weights = PROJECT / "runs" / "steel_ball_user_v8" / "weights" / "best.pt"
    YOLO(str(weights)).train(
        data=str(PROJECT / "configs" / "steel_ball_user_v9.yaml"),
        epochs=24,
        imgsz=640,
        batch=20,
        device=0,
        workers=0,
        project=str(PROJECT / "runs"),
        name="steel_ball_user_v9",
        exist_ok=True,
        optimizer="AdamW",
        lr0=0.00009,
        lrf=0.10,
        momentum=0.92,
        weight_decay=0.0007,
        warmup_epochs=0.5,
        warmup_bias_lr=0.002,
        cos_lr=True,
        patience=7,
        box=8.0,
        cls=0.58,
        dfl=1.6,
        hsv_h=0.007,
        hsv_s=0.22,
        hsv_v=0.24,
        degrees=3.0,
        translate=0.05,
        scale=0.18,
        shear=0.5,
        perspective=0.0001,
        flipud=0.01,
        fliplr=0.5,
        mosaic=0.08,
        close_mosaic=4,
        mixup=0.0,
        erasing=0.04,
        max_det=300,
        cache=False,
        amp=True,
        seed=20260732,
        plots=True,
        save_period=1,
        verbose=True,
    )


if __name__ == "__main__":
    main()
