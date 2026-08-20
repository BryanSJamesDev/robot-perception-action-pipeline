"""
Calibration sanity check.

Opens the live camera feed; click any pixel and this prints the robot
base-frame (x, y) that pixel_to_robot() predicts for it, using the
homography saved by calibrate.py. Use this to sanity-check calibration
against a point you didn't use to fit it -- click a spot, jog the
arm's gripper to it, and see how close the printed (x, y) is to where
the arm actually ends up.

Run with: python -m calibration.check_calibration
Press 'q' to quit.
"""

import cv2

from calibration.pixel_to_robot import pixel_to_robot
from perception.camera import close_camera, grab_frame, open_camera


def _on_click(event, x, y, flags, param) -> None:
    if event != cv2.EVENT_LBUTTONDOWN:
        return
    robot_x, robot_y = pixel_to_robot(x, y)
    print(f"pixel ({x}, {y}) -> robot ({robot_x:.4f}, {robot_y:.4f})")


def check_calibration() -> None:
    open_camera()
    window = "Calibration Check -- click a pixel, 'q' to quit"
    cv2.namedWindow(window)
    cv2.setMouseCallback(window, _on_click)
    try:
        while True:
            frame = grab_frame()
            cv2.imshow(window, frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        close_camera()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    check_calibration()
