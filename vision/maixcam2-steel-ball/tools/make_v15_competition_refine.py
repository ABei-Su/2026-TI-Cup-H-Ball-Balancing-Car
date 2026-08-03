"""Create a competition-like V15 subset without thousand-ball product piles."""

from __future__ import annotations

import json
import os
import shutil
from collections import Counter
from pathlib import Path


PROJECT = Path(__file__).resolve().parents[1]
SOURCE = PROJECT / "datasets" / "user_steelball_v15"
OUTPUT = PROJECT / "datasets" / "user_steelball_v15_competition"
MAX_OBJECTS = 200


def link_or_copy(source: Path, destination: Path):
    destination.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(source, destination)
    except OSError:
        shutil.copy2(source, destination)


def main():
    if OUTPUT.exists():
        raise FileExistsError(f"refusing to overwrite {OUTPUT}")
    report = Counter()
    for split in ("train", "val"):
        for label in sorted((SOURCE / "labels" / split).glob("*.txt")):
            lines = [line for line in label.read_text(
                encoding="utf-8").splitlines() if line.strip()]
            if len(lines) > MAX_OBJECTS:
                report[f"{split}_dense_skipped"] += 1
                report[f"{split}_dense_instances_skipped"] += len(lines)
                continue
            image = SOURCE / "images" / split / f"{label.stem}.jpg"
            link_or_copy(image, OUTPUT / "images" / split / image.name)
            link_or_copy(label, OUTPUT / "labels" / split / label.name)
            report[f"{split}_images"] += 1
            report[f"{split}_instances"] += len(lines)
            report[f"{split}_negatives"] += int(not lines)
    config = PROJECT / "configs" / "steel_ball_user_v15_competition.yaml"
    config.write_text(
        f"path: {OUTPUT.as_posix()}\n"
        "train: images/train\nval: images/val\n"
        "names:\n  0: steel_ball\n", encoding="utf-8")
    report["max_objects_per_image"] = MAX_OBJECTS
    destination = PROJECT / "tests" / "v15_competition_subset.json"
    destination.write_text(json.dumps(dict(report), indent=2), encoding="utf-8")
    print(json.dumps(dict(report), indent=2))
    print(config)


if __name__ == "__main__":
    main()
