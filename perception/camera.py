"""
Camera capture.

Thin wrapper around cv2.VideoCapture for grabbing frames from the
webcam configured in config.py.
"""

import cv2

from config import CAMERA_INDEX, FRAME_HEIGHT, FRAME_WIDTH

_cap = None


def open_camera(index: int = None) -> cv2.VideoCapture:
    """Open (or reopen) the camera device and return the capture object."""
    global _cap
    if _cap is not None:
        close_camera()

    index = CAMERA_INDEX if index is None else index
    _cap = cv2.VideoCapture(index)
    _cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    _cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)

    if not _cap.isOpened():
        _cap = None
        raise RuntimeError(
            f"Could not open camera at index {index}. "
            "Run the camera index check in the README."
        )
    return _cap


def close_camera() -> None:
    """Release the camera device, if open."""
    global _cap
    if _cap is not None:
        _cap.release()
        _cap = None


def grab_frame():
    """Grab a single BGR frame, opening the camera on first use."""
    global _cap
    if _cap is None:
        open_camera()

    ok, frame = _cap.read()
    if not ok:
        raise RuntimeError("Failed to read a frame from the camera.")
    return frame
