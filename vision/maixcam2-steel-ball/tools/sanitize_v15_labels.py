"""Remove physically impossible sphere boxes from an existing V15 dataset."""

from __future__ import annotations

import json
from collections import Counter
from pathlib import Path

import cv2


PROJECT = Path(__file__).resolve().parents[1]
DATA = PROJECT / "datasets" / "user_steelball_v15"


def main():
    report = Counter()
    for split in ("train", "val"):
        for label in sorted((DATA / "labels" / split).glob("*.txt")):
            image = cv2.imread(str(DATA / "images" / split / f"{label.stem}.jpg"))
            if image is None:
                report["missing_image"] += 1
                continue
            height, width = image.shape[:2]
            kept = []
            for line in label.read_text(encoding="utf-8").splitlines():
                fields = line.split()
                if len(fields) != 5:
                    report["invalid_row_removed"] += 1
                    continue
                try:
                    cls, xc, yc, bw, bh = map(float, fields)
                except ValueError:
                    report["invalid_row_removed"] += 1
                    continue
                pixel_w, pixel_h = bw * width, bh * height
                aspect = pixel_w / max(pixel_h, 1e-9)
                side = min(pixel_w, pixel_h)
                valid = (
                    int(cls) == 0 and 0 <= xc <= 1 and 0 <= yc <= 1 and
                    0 < bw <= 1 and 0 < bh <= 1 and side >= 3.0 and
                    0.55 <= aspect <= 1.82 and bw * bh <= 0.80 and
                    xc - bw / 2 >= 0 and xc + bw / 2 <= 1 and
                    yc - bh / 2 >= 0 and yc + bh / 2 <= 1
                )
                if valid:
                    kept.append(
                        f"0 {xc:.7f} {yc:.7f} {bw:.7f} {bh:.7f}")
                    report["kept"] += 1
                else:
                    report["geometry_removed"] += 1
            label.write_text("\n".join(kept) + ("\n" if kept else ""),
                             encoding="utf-8")
            report[f"{split}_files"] += 1
    destination = PROJECT / "tests" / "v15_label_sanitize.json"
    destination.write_text(json.dumps(dict(report), indent=2), encoding="utf-8")
    print(json.dumps(dict(report), indent=2))
    print(destination)


if __name__ == "__main__":
    main()
