"""
Pixel-to-robot coordinate mapping.

Loads the homography saved by calibration/calibrate.py and applies it
to convert camera pixel coordinates into robot base-frame (x, y)
coordinates. Assumes a roughly planar table, so z is not part of this
mapping -- action/ supplies its own fixed/measured height for picks
and places.
"""

import os

import cv2
import numpy as np

from config import CALIBRATION_FILE

_homography = None


def load_calibration() -> np.ndarray:
    """Load (and cache) the saved homography matrix."""
    global _homography
    if _homography is None:
        if not os.path.isfile(CALIBRATION_FILE):
            raise FileNotFoundError(
                f"No calibration found at {CALIBRATION_FILE}. Run `python -m calibration.calibrate` first."
            )
        _homography = np.load(CALIBRATION_FILE)
    return _homography


def pixel_to_robot(pixel_x: float, pixel_y: float) -> tuple[float, float]:
    """Convert a single camera pixel coordinate to a robot base-frame (x, y)."""
    homography = load_calibration()
    point = np.array([[[pixel_x, pixel_y]]], dtype=np.float32)
    transformed = cv2.perspectiveTransform(point, homography)
    robot_x, robot_y = transformed[0, 0]
    return float(robot_x), float(robot_y)
