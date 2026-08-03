"""Build a ground-truth-only, safety-oriented steel-ball dataset.

Design rules:
1. Empty labels in the web archive are treated as *unlabelled*, never negative.
2. Exact duplicate real frames are merged and their boxes are unioned.
3. Train/validation splitting happens before crops to prevent source leakage.
4. Object-centred crops rebalance large balls without pseudo labels.
5. Negative samples come only from the user-confirmed no-ball laboratory video.
"""

from __future__ import annotations

import hashlib
import json
import math
import random
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np


PROJECT = Path(__file__).resolve().parents[1]
SOURCE = Path("E:/ee/training/钢球/extracted")
WEB = SOURCE / "web_996_mixed" / "xunlian300"
REAL = SOURCE / "real_784_labeled" / "dataset"
OUTPUT = PROJECT / "datasets" / "user_steelball_v12"
NO_BALL_VIDEO = Path(
    "D:/电脑管家迁移文件/xwechat_files/wxid_y47m47ptx9d822_adf8/"
    "msg/video/2026-07/ad955df52afbae109714f1c7b532a1fc.mp4"
)
IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".webp", ".bmp"}
SEED = 20260801


def read_image(path: Path) -> np.ndarray | None:
    data = np.fromfile(str(path), dtype=np.uint8)
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def parse_boxes(path: Path, width: int, height: int) -> tuple[np.ndarray, int]:
    boxes: list[list[float]] = []
    rejected = 0
    if not path.exists() or path.stat().st_size == 0:
        return np.empty((0, 4), dtype=np.float32), rejected
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        fields = raw.split()
        if len(fields) != 5:
            rejected += 1
            continue
        try:
            cls = int(float(fields[0]))
            xc, yc, bw, bh = map(float, fields[1:])
        except ValueError:
            rejected += 1
            continue
        if cls != 0 or not np.isfinite((xc, yc, bw, bh)).all():
            rejected += 1
            continue
        x1 = float(np.clip((xc - bw * 0.5) * width, 0, width))
        y1 = float(np.clip((yc - bh * 0.5) * height, 0, height))
        x2 = float(np.clip((xc + bw * 0.5) * width, 0, width))
        y2 = float(np.clip((yc + bh * 0.5) * height, 0, height))
        box_w, box_h = x2 - x1, y2 - y1
        aspect = box_w / max(box_h, 1e-6)
        if min(box_w, box_h) < 3.0 or not 0.45 <= aspect <= 2.20:
            rejected += 1
            continue
        boxes.append([x1, y1, x2, y2])
    return np.asarray(boxes, dtype=np.float32).reshape(-1, 4), rejected


def iou(one: np.ndarray, two: np.ndarray) -> float:
    x1, y1 = np.maximum(one[:2], two[:2])
    x2, y2 = np.minimum(one[2:], two[2:])
    intersection = max(0.0, float(x2 - x1)) * max(0.0, float(y2 - y1))
    area1 = max(0.0, float(one[2] - one[0])) * max(0.0, float(one[3] - one[1]))
    area2 = max(0.0, float(two[2] - two[0])) * max(0.0, float(two[3] - two[1]))
    return intersection / max(area1 + area2 - intersection, 1e-6)


def merge_duplicate_annotations(groups: list[np.ndarray]) -> np.ndarray:
    """Union annotations from exact duplicate frames and merge box jitter."""
    clusters: list[list[np.ndarray]] = []
    candidates = [box for group in groups for box in group]
    candidates.sort(
        key=lambda box: float((box[2] - box[0]) * (box[3] - box[1])),
        reverse=True,
    )
    for box in candidates:
        matched = None
        for cluster in clusters:
            representative = np.median(np.stack(cluster), axis=0)
            if iou(box, representative) >= 0.62:
                matched = cluster
                break
        if matched is None:
            clusters.append([box])
        else:
            matched.append(box)
    if not clusters:
        return np.empty((0, 4), dtype=np.float32)
    return np.asarray(
        [np.median(np.stack(cluster), axis=0) for cluster in clusters],
        dtype=np.float32,
    )


def stable_web_split(path: Path) -> str:
    value = int(hashlib.sha1(path.name.encode()).hexdigest()[:8], 16)
    return "val" if value % 7 == 0 else "train"


def encode_sample(
    image: np.ndarray,
    boxes: np.ndarray,
    split: str,
    stem: str,
) -> None:
    image_dir = OUTPUT / "images" / split
    label_dir = OUTPUT / "labels" / split
    image_dir.mkdir(parents=True, exist_ok=True)
    label_dir.mkdir(parents=True, exist_ok=True)
    image_path = image_dir / f"{stem}.jpg"
    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 94])
    if not ok:
        raise RuntimeError(f"could not encode {stem}")
    encoded.tofile(str(image_path))
    height, width = image.shape[:2]
    lines = []
    for x1, y1, x2, y2 in boxes:
        xc = (x1 + x2) * 0.5 / width
        yc = (y1 + y2) * 0.5 / height
        bw = (x2 - x1) / width
        bh = (y2 - y1) / height
        if min(bw * width, bh * height) >= 2.0:
            lines.append(f"0 {xc:.6f} {yc:.6f} {bw:.6f} {bh:.6f}")
    (label_dir / f"{stem}.txt").write_text(
        "\n".join(lines) + ("\n" if lines else ""), encoding="utf-8"
    )


def crop_boxes(
    boxes: np.ndarray,
    x1: int,
    y1: int,
    x2: int,
    y2: int,
) -> np.ndarray:
    if not len(boxes):
        return np.empty((0, 4), dtype=np.float32)
    centres = (boxes[:, :2] + boxes[:, 2:]) * 0.5
    keep = (
        (centres[:, 0] >= x1) & (centres[:, 0] < x2)
        & (centres[:, 1] >= y1) & (centres[:, 1] < y2)
    )
    selected = boxes[keep].copy()
    if not len(selected):
        return selected
    selected[:, [0, 2]] = np.clip(selected[:, [0, 2]], x1, x2) - x1
    selected[:, [1, 3]] = np.clip(selected[:, [1, 3]], y1, y2) - y1
    widths = selected[:, 2] - selected[:, 0]
    heights = selected[:, 3] - selected[:, 1]
    return selected[(widths >= 2.0) & (heights >= 2.0)]


def train_crops(
    image: np.ndarray,
    boxes: np.ndarray,
    stem: str,
    report: Counter,
) -> None:
    height, width = image.shape[:2]

    # Overlapping grid tiles preserve surrounding clutter and make small,
    # densely-labelled balls useful at the 320-pixel deployment resolution.
    side = max(192, int(round(min(width, height) * 0.62)))
    side = min(side, width, height)
    nx = max(1, int(math.ceil((width - side) / max(1, side * 0.72))) + 1)
    ny = max(1, int(math.ceil((height - side) / max(1, side * 0.72))) + 1)
    xs = np.linspace(0, max(0, width - side), nx, dtype=int)
    ys = np.linspace(0, max(0, height - side), ny, dtype=int)
    tile_index = 0
    for y1 in ys:
        for x1 in xs:
            x2, y2 = int(x1 + side), int(y1 + side)
            selected = crop_boxes(boxes, int(x1), int(y1), x2, y2)
            if not len(selected):
                continue
            encode_sample(
                image[int(y1):y2, int(x1):x2],
                selected,
                "train",
                f"{stem}_tile{tile_index:02d}",
            )
            tile_index += 1
            report["train_grid_crops"] += 1
            report["train_grid_instances"] += len(selected)

    # Pick spatially distinct large/medium objects. Two context scales create
    # 25-45% frame-diameter examples, specifically fixing large-ball recall.
    areas = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
    order = np.argsort(-areas)
    chosen: list[int] = []
    for index in order:
        centre = (boxes[index, :2] + boxes[index, 2:]) * 0.5
        if all(
            np.linalg.norm(
                centre - (boxes[old, :2] + boxes[old, 2:]) * 0.5
            ) > 0.12 * min(width, height)
            for old in chosen
        ):
            chosen.append(int(index))
        if len(chosen) == 4:
            break
    for focus_index, index in enumerate(chosen):
        box = boxes[index]
        cx, cy = (box[:2] + box[2:]) * 0.5
        diameter = max(float(box[2] - box[0]), float(box[3] - box[1]))
        factor = 2.35 if focus_index % 2 == 0 else 3.35
        crop_side = int(round(np.clip(diameter * factor, 96, min(width, height))))
        x1 = int(np.clip(round(cx - crop_side * 0.5), 0, width - crop_side))
        y1 = int(np.clip(round(cy - crop_side * 0.5), 0, height - crop_side))
        x2, y2 = x1 + crop_side, y1 + crop_side
        selected = crop_boxes(boxes, x1, y1, x2, y2)
        if not len(selected):
            continue
        encode_sample(
            image[y1:y2, x1:x2],
            selected,
            "train",
            f"{stem}_focus{focus_index:02d}",
        )
        report["train_focus_crops"] += 1
        report["train_focus_instances"] += len(selected)


def add_positive(
    image: np.ndarray,
    boxes: np.ndarray,
    split: str,
    stem: str,
    report: Counter,
) -> None:
    if not len(boxes):
        return
    encode_sample(image, boxes, split, f"{stem}_full")
    report[f"{split}_positive_full"] += 1
    report[f"{split}_positive_instances"] += len(boxes)
    if split == "train":
        train_crops(image, boxes, stem, report)


def prepare_web(report: Counter) -> None:
    for image_path in sorted((WEB / "images").iterdir()):
        if image_path.suffix.lower() not in IMAGE_EXTS:
            continue
        image = read_image(image_path)
        if image is None:
            report["web_unreadable"] += 1
            continue
        height, width = image.shape[:2]
        boxes, rejected = parse_boxes(
            WEB / "labels" / f"{image_path.stem}.txt", width, height
        )
        report["web_rejected_boxes"] += rejected
        if not len(boxes):
            report["web_unlabelled_ignored"] += 1
            continue
        split = stable_web_split(image_path)
        add_positive(image, boxes, split, f"web_{image_path.stem}", report)
        report[f"web_{split}_sources"] += 1


def prepare_real(report: Counter) -> None:
    groups: dict[str, list[tuple[Path, np.ndarray, np.ndarray]]] = defaultdict(list)
    for image_path in sorted((REAL / "images").iterdir()):
        if image_path.suffix.lower() not in IMAGE_EXTS:
            continue
        image = read_image(image_path)
        if image is None:
            report["real_unreadable"] += 1
            continue
        height, width = image.shape[:2]
        boxes, rejected = parse_boxes(
            REAL / "labels" / f"{image_path.stem}.txt", width, height
        )
        report["real_rejected_boxes"] += rejected
        digest = hashlib.sha1(image_path.read_bytes()).hexdigest()
        groups[digest].append((image_path, image, boxes))
    report["real_input_frames"] = sum(len(records) for records in groups.values())
    report["real_exact_unique_frames"] = len(groups)
    for unique_index, records in enumerate(groups.values()):
        image_path, image, _ = records[0]
        merged = merge_duplicate_annotations([record[2] for record in records])
        if not len(merged):
            report["real_unlabelled_ignored"] += 1
            continue
        source_video = image_path.stem.split(".")[0]
        split = "val" if source_video == "2" else "train"
        stem = f"real_{source_video}_{unique_index:04d}"
        add_positive(image, merged, split, stem, report)
        report[f"real_{split}_sources"] += 1


def perceptual_hash(frame: np.ndarray) -> np.ndarray:
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.resize(gray, (16, 16), interpolation=cv2.INTER_AREA)
    coeff = cv2.dct(np.float32(gray))[:8, :8]
    threshold = float(np.median(coeff.reshape(-1)[1:]))
    return (coeff > threshold).reshape(-1)


def prepare_no_ball_video(report: Counter) -> None:
    cap = cv2.VideoCapture(str(NO_BALL_VIDEO))
    if not cap.isOpened():
        raise FileNotFoundError(NO_BALL_VIDEO)
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    candidates = np.linspace(0, max(0, total - 1), 260, dtype=int)
    accepted_hashes: list[np.ndarray] = []
    accepted: list[tuple[int, np.ndarray]] = []
    for index in candidates:
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(index))
        ok, frame = cap.read()
        if not ok:
            continue
        value = perceptual_hash(frame)
        if accepted_hashes and min(
            int(np.count_nonzero(value != previous))
            for previous in accepted_hashes
        ) < 2:
            continue
        accepted_hashes.append(value)
        accepted.append((int(index), frame))
    cap.release()

    rng = random.Random(SEED)
    cutoff = int(round(total * 0.72))
    for order, (frame_index, frame) in enumerate(accepted):
        split = "train" if frame_index < cutoff else "val"
        encode_sample(
            frame,
            np.empty((0, 4), dtype=np.float32),
            split,
            f"noball_full_{order:04d}",
        )
        report[f"{split}_negative_full"] += 1
        if split != "train":
            continue
        height, width = frame.shape[:2]
        side = min(width, height)
        for crop_index in range(2):
            scale = rng.uniform(0.48, 0.78)
            crop_side = max(128, int(round(side * scale)))
            x1 = rng.randint(0, max(0, width - crop_side))
            y1 = rng.randint(0, max(0, height - crop_side))
            encode_sample(
                frame[y1:y1 + crop_side, x1:x1 + crop_side],
                np.empty((0, 4), dtype=np.float32),
                "train",
                f"noball_crop_{order:04d}_{crop_index}",
            )
            report["train_negative_crops"] += 1


def main() -> None:
    if OUTPUT.exists():
        raise FileExistsError(f"refusing to overwrite existing dataset: {OUTPUT}")
    report: Counter = Counter()
    prepare_web(report)
    prepare_real(report)
    prepare_no_ball_video(report)
    result = dict(report)
    for split in ("train", "val"):
        result[f"{split}_images_total"] = len(list((OUTPUT / "images" / split).iterdir()))
        result[f"{split}_labels_total"] = len(list((OUTPUT / "labels" / split).iterdir()))
    result["output"] = str(OUTPUT)
    report_path = PROJECT / "tests" / "user_dataset_v12_prepare.json"
    report_path.write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(result, ensure_ascii=True, indent=2))
    print(f"saved={report_path}")


if __name__ == "__main__":
    main()
