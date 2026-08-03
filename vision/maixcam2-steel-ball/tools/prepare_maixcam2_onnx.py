"""Expose YOLO11 feature maps and force the ONNX IR accepted by Pulsar2."""

from __future__ import annotations

import argparse
from pathlib import Path

import onnx


PROJECT = Path(__file__).resolve().parents[1]
OUTPUTS = [
    "/model.23/Concat_output_0",
    "/model.23/Concat_1_output_0",
    "/model.23/Concat_2_output_0",
]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path, nargs="?",
                        default=PROJECT / "artifacts" / "steel_ball_yolo11n_320x256.onnx")
    parser.add_argument("output", type=Path, nargs="?",
                        default=PROJECT / "convert_maixcam2" / "export.onnx")
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    onnx.utils.extract_model(str(args.input), str(args.output), ["images"], OUTPUTS)
    model = onnx.load(str(args.output))
    model.ir_version = 10
    onnx.checker.check_model(model)
    onnx.save(model, str(args.output))
    print("inputs", [(x.name, [d.dim_value for d in x.type.tensor_type.shape.dim])
                     for x in model.graph.input])
    print("outputs", [(x.name, [d.dim_value for d in x.type.tensor_type.shape.dim])
                      for x in model.graph.output])
    print(args.output)


if __name__ == "__main__":
    main()
