"""Initial crate mask for FoundationPose: colour thresholds (HSV), largest component, convex hull.

Default thresholds = colour of the CAD model (RGB 160, 72, 42). Calibrate them on an image of the robot's
camera taken under the site's lighting, with a rectangle drawn on a face of the crate:

    python segmentation.py --image capture/color.png --roi X Y W H --out hsv_crate.json

Writes the thresholds and <out>_check.png (crate in green) to check the result.
"""

from __future__ import annotations

import argparse
import json
import math
import os

import cv2
import numpy as np
from geometry import convex_hull_mask

# OpenCV hue (0-180) ~ 8 for RGB(160, 72, 42), saturation ~ 190; skin is less saturated.
DEFAULT_HSV = {"h_center": 8.0, "h_tol": 10.0, "s_min": 110.0, "v_min": 40.0}


def load_hsv(path: str | None) -> dict[str, float]:
    """Colour thresholds from a JSON file written by this script, or the defaults.

    Args:
        path: JSON file, may not exist.

    Returns:
        Thresholds h_center, h_tol, s_min, v_min.
    """
    if path and os.path.isfile(path):
        with open(path) as f:
            data = json.load(f)
        return {k: float(data[k]) for k in DEFAULT_HSV}
    return dict(DEFAULT_HSV)


def color_mask(rgb: np.ndarray, hsv_cfg: dict[str, float], depth: np.ndarray | None = None,
               min_area_frac: float = 0.003) -> np.ndarray | None:
    """Boolean mask of the crate, or None if nothing plausible is found.

    Args:
        rgb: (H, W, 3) uint8 RGB image.
        hsv_cfg: Colour thresholds.
        depth: Optional depth: pixels without depth are excluded.
        min_area_frac: Minimum area of the crate, as a fraction of the image.

    Returns:
        (H, W) boolean mask or None.
    """
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    dh = np.abs(hsv[..., 0].astype(np.int16) - int(round(hsv_cfg["h_center"])))
    dh = np.minimum(dh, 180 - dh)  # hue is circular (red = 0 = 180)
    m = (dh <= hsv_cfg["h_tol"]) & (hsv[..., 1] >= hsv_cfg["s_min"]) & (hsv[..., 2] >= hsv_cfg["v_min"])
    if depth is not None:
        m &= depth > 0
    m = m.astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15)))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
    if n <= 1:
        return None
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[i, cv2.CC_STAT_AREA] < min_area_frac * m.size:
        return None
    return convex_hull_mask(labels == i).astype(bool)


def hsv_from_roi(rgb: np.ndarray, rect: tuple[int, int, int, int]) -> dict[str, float]:
    """Colour thresholds estimated on a rectangle drawn on the crate.

    Args:
        rgb: (H, W, 3) uint8 RGB image.
        rect: x, y, width, height in pixels.

    Returns:
        Thresholds h_center, h_tol, s_min, v_min.
    """
    x, y, w, h = rect
    px = cv2.cvtColor(rgb[y:y + h, x:x + w], cv2.COLOR_RGB2HSV).reshape(-1, 3).astype(np.float64)
    if len(px) < 20:
        raise ValueError("rectangle too small")
    angle = px[:, 0] * (2 * math.pi / 180.0)
    c, s = np.cos(angle).mean(), np.sin(angle).mean()
    h_center = (math.atan2(s, c) % (2 * math.pi)) * 180.0 / (2 * math.pi)
    circ_std = math.sqrt(max(0.0, -2.0 * math.log(max(math.hypot(c, s), 1e-9)))) * 180.0 / (2 * math.pi)
    return {
        "h_center": round(h_center, 2),
        "h_tol": round(float(np.clip(3.0 * circ_std, 5.0, 25.0)), 2),
        "s_min": round(float(max(30.0, 0.8 * np.percentile(px[:, 1], 5))), 1),
        "v_min": round(float(max(20.0, 0.6 * np.percentile(px[:, 2], 5))), 1),
    }


def overlay(rgb: np.ndarray, mask: np.ndarray | None) -> np.ndarray:
    """BGR image with the mask in green.

    Args:
        rgb: (H, W, 3) uint8 RGB image.
        mask: Boolean mask or None.

    Returns:
        BGR image.
    """
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if mask is not None:
        tint = bgr.copy()
        tint[mask] = (0, 255, 0)
        bgr = cv2.addWeighted(bgr, 0.6, tint, 0.4, 0)
    return bgr


def main() -> None:
    """Calibrate the colour thresholds on a rectangle of an image."""
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--image", required=True, help="colour image (e.g. capture/color.png)")
    parser.add_argument("--roi", nargs=4, type=int, required=True, metavar=("X", "Y", "W", "H"),
                        help="rectangle on a face of the crate")
    parser.add_argument("--out", default="hsv_crate.json")
    args = parser.parse_args()
    bgr = cv2.imread(args.image, cv2.IMREAD_COLOR)
    if bgr is None:
        raise SystemExit(f"cannot read {args.image}")
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    cfg = hsv_from_roi(rgb, tuple(args.roi))
    with open(args.out, "w") as f:
        json.dump(cfg, f, indent=2)
    mask = color_mask(rgb, cfg)
    check = os.path.splitext(args.out)[0] + "_check.png"
    cv2.imwrite(check, overlay(rgb, mask))
    print(f"thresholds {cfg} -> {args.out}; check {check} ({'crate found' if mask is not None else 'NOTHING FOUND'})")


if __name__ == "__main__":
    main()
