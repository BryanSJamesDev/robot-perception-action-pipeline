"""
HSV color picker.

Opens the webcam; click any pixel in the live frame and its BGR/HSV
values print to the terminal. Use this to read off the actual HSV
values of your cups so you can set config.CUP_COLOR_RANGES from real
numbers instead of guessing.

Run with: python -m perception.hsv_picker
Press 'q' to quit.
"""

import cv2

from perception.camera import close_camera, grab_frame, open_camera

_current_bgr = None
_current_hsv = None


def _on_click(event, x, y, flags, param) -> None:
    if event != cv2.EVENT_LBUTTONDOWN or _current_hsv is None:
        return
    b, g, r = (int(c) for c in _current_bgr[y, x])
    h, s, v = (int(c) for c in _current_hsv[y, x])
    print(f"pixel ({x}, {y})  BGR=({b}, {g}, {r})  HSV=({h}, {s}, {v})")


def pick_hsv() -> None:
    """Live webcam window; click a pixel to print its HSV value. Press 'q' to quit."""
    global _current_bgr, _current_hsv
    open_camera()
    window = "HSV Picker -- click a pixel, 'q' to quit"
    cv2.namedWindow(window)
    cv2.setMouseCallback(window, _on_click)
    try:
        while True:
            _current_bgr = grab_frame()
            _current_hsv = cv2.cvtColor(_current_bgr, cv2.COLOR_BGR2HSV)
            cv2.imshow(window, _current_bgr)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        close_camera()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    pick_hsv()
