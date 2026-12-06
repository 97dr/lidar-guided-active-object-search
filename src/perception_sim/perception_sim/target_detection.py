"""Replaceable RGB detection and model-independent depth localization."""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class Detection:
    box: tuple[int, int, int, int]  # Exclusive upper pixel bounds.
    confidence: float
    mask: np.ndarray | None = None  # Optional full-image segmentation mask.


class ColorMarkerDetector:
    """Detect a neighboring magenta/cyan pair on the remote's face."""

    def detect(self, rgb: np.ndarray) -> Detection | None:
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        magenta = cv2.inRange(hsv, (143, 115, 65), (179, 255, 255))
        cyan = cv2.inRange(hsv, (82, 100, 65), (108, 255, 255))
        union = cv2.bitwise_or(magenta, cyan)
        grouped = cv2.dilate(union, np.ones((3, 3), dtype=np.uint8))
        count, labels, stats, _ = cv2.connectedComponentsWithStats(grouped)
        best = None
        for label in range(1, count):
            x, y, w, h, _ = map(int, stats[label])
            if max(w, h) > 80:
                continue
            region = np.s_[y:y+h, x:x+w]
            component = labels[region] == label
            pink_count = np.count_nonzero(component & (magenta[region] > 0))
            blue_count = np.count_nonzero(component & (cyan[region] > 0))
            if min(pink_count, blue_count) < 2:
                continue
            support = pink_count + blue_count
            balance = 2 * min(pink_count, blue_count) / support
            confidence = min(support / 16, 1.0) * (0.6 + 0.4 * balance)
            if best is None or confidence > best.confidence:
                mask = np.zeros(union.shape, dtype=bool)
                mask[region] = component & (union[region] > 0)
                best = Detection((x, y, x+w, y+h), confidence, mask)
        return best


def back_project(detection: Detection, depth: np.ndarray, intrinsics):
    """Return a representative surface point in optical axes, or None."""
    fx, fy, cx, cy = intrinsics
    if not np.all(np.isfinite(intrinsics)) or min(fx, fy) <= 0:
        return None
    x0, y0, x1, y1 = detection.box
    height, width = depth.shape
    x0, x1 = np.clip([x0, x1], 0, width)
    y0, y1 = np.clip([y0, y1], 0, height)
    if x1 <= x0 or y1 <= y0:
        return None
    if detection.mask is None:
        # Box-only backends sample the central region to suppress background edges.
        dx, dy = (x1-x0)//4, (y1-y0)//4
        x0, x1, y0, y1 = x0+dx, x1-dx, y0+dy, y1-dy
        selected = np.ones((y1-y0, x1-x0), dtype=bool)
    else:
        selected = detection.mask[y0:y1, x0:x1]
    region = depth[y0:y1, x0:x1]
    valid = selected & np.isfinite(region) & (region >= 0.15) & (region <= 6.0)
    rows, cols = np.nonzero(valid)
    values = region[valid]
    if len(values) < 3:
        return None
    median = np.median(values)
    tolerance = np.clip(3 * np.median(np.abs(values-median)), 0.015, 0.065)
    inlier = np.abs(values-median) <= tolerance
    if np.count_nonzero(inlier) < 3:
        return None
    z = values[inlier]
    # Gazebo reports intrinsics in pixel-edge coordinates.
    x = (cols[inlier] + x0 + 0.5 - cx) * z / fx
    y = (rows[inlier] + y0 + 0.5 - cy) * z / fy
    return tuple(float(np.median(axis)) for axis in (x, y, z))
