"""Export a steel-ball detector to a fixed rectangular ONNX for MaixCAM2."""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path

import onnx
from ultralytics import YOLO


PROJECT = Path(__file__).resolve().parents[1]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", type=Path,
                        default=PROJECT / "runs" / "steel_ball_yolo11n" / "weights" / "best.pt")
    parser.add_argument("--output", type=Path,
                        default=PROJECT / "artifacts" / "steel_ball_yolo11n_320x256.onnx")
    parser.add_argument("--width", type=int, default=320)
    parser.add_argument("--height", type=int, default=256)
    args = parser.parse_args()
    exported = YOLO(str(args.weights)).export(
        format="onnx", imgsz=(args.height, args.width), opset=17,
        simplify=True, dynamic=False, batch=1,
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(exported, args.output)
    # Keep compatibility with Pulsar2 and the ONNX Runtime bundled on the PC.
    graph = onnx.load(str(args.output))
    graph.ir_version = 10
    onnx.checker.check_model(graph)
    onnx.save(graph, str(args.output))
    print(args.output)


if __name__ == "__main__":
    main()
