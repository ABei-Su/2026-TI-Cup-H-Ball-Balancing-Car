"""Fine-tune the supplied steel-ball model on deduplicated real data."""

from __future__ import annotations

import os
from pathlib import Path


PROJECT = Path(__file__).resolve().parents[1]
os.environ.setdefault("YOLO_CONFIG_DIR", str(PROJECT / ".ultralytics"))

from ultralytics import YOLO
import ultralytics.data.dataset as yolo_dataset


class SequentialPool:
    """Sandbox-safe replacement for label-cache ThreadPool."""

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
        data=str(PROJECT / "configs" / "steel_ball_user_v8.yaml"),
        epochs=36,
        imgsz=640,
        batch=16,
        device=0,
        workers=0,
        project=str(PROJECT / "runs"),
        name="steel_ball_user_v8",
        exist_ok=True,
        optimizer="AdamW",
        lr0=0.00018,
        lrf=0.08,
        momentum=0.92,
        weight_decay=0.0007,
        warmup_epochs=1.0,
        warmup_bias_lr=0.005,
        cos_lr=True,
        patience=9,
        box=8.0,
        cls=0.62,
        dfl=1.6,
        hsv_h=0.008,
        hsv_s=0.28,
        hsv_v=0.28,
        degrees=4.0,
        translate=0.06,
        scale=0.24,
        shear=0.8,
        perspective=0.00015,
        flipud=0.02,
        fliplr=0.5,
        mosaic=0.15,
        close_mosaic=5,
        mixup=0.0,
        erasing=0.08,
        max_det=300,
        cache=False,
        amp=True,
        seed=20260728,
        plots=True,
        save_period=1,
        verbose=True,
    )


if __name__ == "__main__":
    main()
