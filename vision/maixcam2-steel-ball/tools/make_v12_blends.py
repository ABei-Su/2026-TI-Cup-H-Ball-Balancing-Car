"""Blend the recall-oriented V11 and safety-oriented V12 checkpoints."""

from __future__ import annotations

import copy
from pathlib import Path

import torch


PROJECT = Path(__file__).resolve().parents[1]
RECALL_MODEL = PROJECT / "runs" / "steel_ball_user_v11" / "weights" / "epoch2.pt"
SAFE_MODEL = PROJECT / "runs" / "steel_ball_user_v12" / "weights" / "best.pt"
OUTPUT = PROJECT / "runs" / "steel_ball_v12_blends"


def main() -> None:
    recall_checkpoint = torch.load(
        RECALL_MODEL, map_location="cpu", weights_only=False
    )
    safe_checkpoint = torch.load(
        SAFE_MODEL, map_location="cpu", weights_only=False
    )
    recall_model = (recall_checkpoint.get("ema") or
                    recall_checkpoint["model"]).float()
    safe_model = (safe_checkpoint.get("ema") or safe_checkpoint["model"]).float()
    recall_state = recall_model.state_dict()
    safe_state = safe_model.state_dict()
    if recall_state.keys() != safe_state.keys():
        raise RuntimeError("V11 and V12 model structures do not match")

    OUTPUT.mkdir(parents=True, exist_ok=True)
    for safe_alpha in (0.15, 0.30, 0.45, 0.60, 0.75, 0.90):
        blended_state = {}
        for key, recall_value in recall_state.items():
            safe_value = safe_state[key]
            if recall_value.is_floating_point():
                blended_state[key] = (
                    recall_value * (1.0 - safe_alpha) + safe_value * safe_alpha
                )
            else:
                blended_state[key] = safe_value.clone()
        blended = copy.deepcopy(recall_model).float()
        blended.load_state_dict(blended_state)
        checkpoint = dict(recall_checkpoint)
        checkpoint["model"] = blended.half()
        checkpoint["ema"] = None
        checkpoint["optimizer"] = None
        checkpoint["updates"] = 0
        path = OUTPUT / f"v11_v12_safe{int(round(safe_alpha * 100)):02d}.pt"
        torch.save(checkpoint, path)
        print(path)


if __name__ == "__main__":
    main()
