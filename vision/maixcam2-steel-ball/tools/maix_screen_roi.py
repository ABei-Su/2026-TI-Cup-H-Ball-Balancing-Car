"""Recover the 5:4 MaixCAM preview from a phone recording of its screen."""

from __future__ import annotations

import cv2
import numpy as np


def order_quad(points: np.ndarray) -> np.ndarray:
    points = np.asarray(points, dtype=np.float32).reshape(4, 2)
    sums = points.sum(axis=1)
    differences = np.diff(points, axis=1).reshape(-1)
    return np.asarray(
        [
            points[np.argmin(sums)],
            points[np.argmin(differences)],
            points[np.argmax(sums)],
            points[np.argmax(differences)],
        ],
        dtype=np.float32,
    )


def detect_preview_quad(
    frame: np.ndarray,
    previous: np.ndarray | None = None,
) -> np.ndarray | None:
    """Find the bright 5:4 LCD content bounded by the black display bezel."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape
    frame_area = float(width * height)
    kernel_size = max(7, int(round(min(width, height) * 0.024)) | 1)
    kernel = np.ones((kernel_size, kernel_size), dtype=np.uint8)
    candidates: list[tuple[float, np.ndarray]] = []

    for threshold in (70, 80, 90, 100, 110, 120, 130, 140):
        binary = np.uint8(gray > threshold) * 255
        binary = cv2.morphologyEx(
            binary, cv2.MORPH_CLOSE, kernel, iterations=2
        )
        contours, _ = cv2.findContours(
            binary, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE
        )
        for contour in contours:
            contour_area = float(abs(cv2.contourArea(contour)))
            area_ratio = contour_area / frame_area
            if not 0.025 <= area_ratio <= 0.37:
                continue
            rect = cv2.minAreaRect(contour)
            rect_width, rect_height = map(float, rect[1])
            if min(rect_width, rect_height) < 115:
                continue
            aspect = max(rect_width, rect_height) / max(
                1.0, min(rect_width, rect_height)
            )
            if not 1.05 <= aspect <= 1.55:
                continue
            centre_x, centre_y = map(float, rect[0])
            if not 0.08 * width <= centre_x <= 0.92 * width:
                continue
            if not 0.10 * height <= centre_y <= 0.72 * height:
                continue
            quad = order_quad(cv2.boxPoints(rect))
            edge_width = (
                np.linalg.norm(quad[1] - quad[0])
                + np.linalg.norm(quad[2] - quad[3])
            ) * 0.5
            edge_height = (
                np.linalg.norm(quad[3] - quad[0])
                + np.linalg.norm(quad[2] - quad[1])
            ) * 0.5
            oriented_aspect = edge_width / max(edge_height, 1.0)
            if not 1.02 <= oriented_aspect <= 1.60:
                continue
            score = 5.0 * abs(np.log(oriented_aspect / 1.25))
            score += 0.28 * abs(centre_x / width - 0.5)
            score += 0.18 * abs(centre_y / height - 0.40)
            score -= 0.20 * area_ratio
            if previous is not None:
                displacement = float(np.mean(np.linalg.norm(
                    quad - previous, axis=1
                )))
                score += 0.010 * displacement
            candidates.append((score, quad))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0])
    return candidates[0][1]


def warp_preview(
    frame: np.ndarray,
    quad: np.ndarray,
    width: int = 320,
    height: int = 256,
) -> np.ndarray:
    destination = np.asarray(
        [[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]],
        dtype=np.float32,
    )
    transform = cv2.getPerspectiveTransform(
        np.asarray(quad, dtype=np.float32), destination
    )
    return cv2.warpPerspective(frame, transform, (width, height))
