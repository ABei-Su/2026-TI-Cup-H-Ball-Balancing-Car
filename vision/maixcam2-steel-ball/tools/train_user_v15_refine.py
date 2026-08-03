"""Fast V15 refinement: save every epoch, defer expensive validation.

The dense validation set can contain over 900 balls in one image and costs far
more than a training epoch.  We therefore train without per-epoch validation
and select checkpoints using the dedicated competition-video regression.
"""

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
    initial = PROJECT / "runs" / "steel_ball_user_v15" / "weights" / "epoch0.pt"
    YOLO(str(initial)).train(
        data=str(PROJECT / "configs" / "steel_ball_user_v15.yaml"),
        epochs=8,
        imgsz=640,
        batch=12,
        device=0,
        workers=0,
        project=str(PROJECT / "runs"),
        name="steel_ball_user_v15_refine",
        exist_ok=False,
        optimizer="AdamW",
        lr0=0.00010,
        lrf=0.12,
        momentum=0.92,
        weight_decay=0.0008,
        warmup_epochs=0.25,
        warmup_bias_lr=0.005,
        cos_lr=True,
        box=8.0,
        cls=1.30,
        dfl=1.5,
        hsv_h=0.008,
        hsv_s=0.18,
        hsv_v=0.22,
        degrees=3.0,
        translate=0.06,
        scale=0.25,
        shear=1.0,
        perspective=0.0002,
        flipud=0.10,
        fliplr=0.5,
        mosaic=0.18,
        close_mosaic=2,
        mixup=0.0,
        erasing=0.05,
        max_det=1200,
        cache=False,
        amp=True,
        seed=20260726,
        deterministic=True,
        val=False,
        plots=False,
        save_period=1,
        verbose=True,
    )


if __name__ == "__main__":
    main()
