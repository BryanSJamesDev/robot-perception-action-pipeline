"""
Cup detection.

Finds solid-color plastic cups in a webcam frame via HSV color
thresholding + contour analysis. Color ranges live in
config.CUP_COLOR_RANGES so they can be tuned without touching this
file -- run debug_view() standalone to tune them live.
"""

import cv2
import numpy as np

from config import CUP_COLOR_RANGES, CUP_MIN_CIRCULARITY, MIN_CUP_CONTOUR_AREA
from perception.camera import close_camera, grab_frame, open_camera

# Morphological kernel used to clean up speckle noise in each color mask
# before contour detection.
_NOISE_KERNEL = np.ones((5, 5), np.uint8)


def detect_cups(frame) -> list[dict]:
    """
    Detect cups in a BGR frame.

    Returns a list of dicts: {"color": str, "pixel_x": int, "pixel_y": int,
    "radius": int}, one per detected cup.
    """
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    detections = []

    for color_name, hsv_range in CUP_COLOR_RANGES.items():
        mask = _color_mask(hsv, hsv_range)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _NOISE_KERNEL)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _NOISE_KERNEL)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            cup = _contour_to_cup(contour, color_name)
            if cup is not None:
                detections.append(cup)

    return detections


def _color_mask(hsv_frame, hsv_range: dict):
    """Binary mask for one color. Handles hues that wrap past 180 (e.g. red)."""
    lower = np.array(hsv_range["lower"], dtype=np.uint8)
    upper = np.array(hsv_range["upper"], dtype=np.uint8)

    if lower[0] <= upper[0]:
        return cv2.inRange(hsv_frame, lower, upper)

    # Hue wraps around the color circle: OR the two halves together.
    low_half = cv2.inRange(hsv_frame, lower, np.array([180, upper[1], upper[2]]))
    high_half = cv2.inRange(hsv_frame, np.array([0, lower[1], lower[2]]), upper)
    return cv2.bitwise_or(low_half, high_half)


def _contour_to_cup(contour, color_name: str):
    """Validate a contour as a round-enough cup and return its detection dict, or None."""
    area = cv2.contourArea(contour)
    if area < MIN_CUP_CONTOUR_AREA:
        return None

    _, _, w, h = cv2.boundingRect(contour)
    if max(w, h) == 0:
        return None
    circularity = min(w, h) / max(w, h)
    if circularity < CUP_MIN_CIRCULARITY:
        return None

    (cx, cy), radius = cv2.minEnclosingCircle(contour)
    return {
        "color": color_name,
        "pixel_x": int(cx),
        "pixel_y": int(cy),
        "radius": int(radius),
    }


def debug_view() -> None:
    """
    Live webcam window with detected cups drawn on top (circle + color
    label). Use this to tune config.CUP_COLOR_RANGES against real cups
    under real lighting. Press 'q' to quit.
    """
    open_camera()
    try:
        while True:
            frame = grab_frame()
            for cup in detect_cups(frame):
                center = (cup["pixel_x"], cup["pixel_y"])
                cv2.circle(frame, center, cup["radius"], (0, 255, 0), 2)
                cv2.circle(frame, center, 3, (0, 0, 255), -1)
                label = f'{cup["color"]} r={cup["radius"]}'
                cv2.putText(
                    frame,
                    label,
                    (center[0] - 20, center[1] - cup["radius"] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    2,
                )

            cv2.imshow("Cup Detection Debug (q to quit)", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        close_camera()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    debug_view()
