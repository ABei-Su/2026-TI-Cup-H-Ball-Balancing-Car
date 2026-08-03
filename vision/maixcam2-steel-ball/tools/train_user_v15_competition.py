"""Final low-LR refinement on competition-like scenes and all hard negatives."""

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
    yolo_dataset.ThreadPool = SequentialPool
    initial = (PROJECT / "runs" / "steel_ball_user_v15_refine" /
               "weights" / "epoch3.pt")
    YOLO(str(initial)).train(
        data=str(PROJECT / "configs" /
                 "steel_ball_user_v15_competition.yaml"),
        epochs=4,
        imgsz=640,
        batch=12,
        device=0,
        workers=0,
        project=str(PROJECT / "runs"),
        name="steel_ball_user_v15_competition",
        exist_ok=False,
        optimizer="AdamW",
        lr0=0.000045,
        lrf=0.20,
        momentum=0.92,
        weight_decay=0.0008,
        warmup_epochs=0.15,
        warmup_bias_lr=0.001,
        cos_lr=True,
        box=8.0,
        cls=1.45,
        dfl=1.5,
        hsv_h=0.006,
        hsv_s=0.14,
        hsv_v=0.18,
        degrees=2.0,
        translate=0.04,
        scale=0.18,
        shear=0.5,
        perspective=0.0001,
        flipud=0.05,
        fliplr=0.5,
        mosaic=0.0,
        mixup=0.0,
        erasing=0.02,
        max_det=300,
        cache=False,
        amp=True,
        seed=20260727,
        deterministic=True,
        val=False,
        plots=False,
        save_period=1,
        verbose=True,
    )


if __name__ == "__main__":
    main()
