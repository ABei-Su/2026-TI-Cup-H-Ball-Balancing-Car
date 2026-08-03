"""Safety-oriented fine-tuning from the user's supplied steel-ball checkpoint."""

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
    weights = Path("E:/ee/training/钢球/steelball_yolo11n_640_best.pt")
    YOLO(str(weights)).train(
        data=str(PROJECT / "configs" / "steel_ball_user_v12.yaml"),
        epochs=18,
        imgsz=320,
        batch=48,
        device=0,
        workers=0,
        project=str(PROJECT / "runs"),
        name="steel_ball_user_v12",
        exist_ok=False,
        optimizer="AdamW",
        lr0=0.00008,
        lrf=0.15,
        momentum=0.92,
        weight_decay=0.0008,
        warmup_epochs=0.8,
        warmup_bias_lr=0.002,
        cos_lr=True,
        patience=18,
        box=8.0,
        cls=0.85,
        dfl=1.5,
        hsv_h=0.004,
        hsv_s=0.14,
        hsv_v=0.16,
        degrees=2.0,
        translate=0.035,
        scale=0.16,
        shear=0.0,
        perspective=0.0,
        flipud=0.0,
        fliplr=0.5,
        mosaic=0.08,
        close_mosaic=5,
        mixup=0.0,
        erasing=0.02,
        max_det=600,
        cache=False,
        amp=True,
        seed=20260802,
        plots=True,
        save_period=1,
        verbose=True,
    )


if __name__ == "__main__":
    main()
