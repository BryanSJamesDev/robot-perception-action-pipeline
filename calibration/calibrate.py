"""
Pixel-to-robot calibration.

Interactive tool: shows the live camera feed. For each left-click on a
point on the table, prompts you to jog the arm's gripper to that
physical point and press Enter. At that moment it reads the arm's
current joint angles and runs forward kinematics (lerobot + placo, via
the SO-101 URDF) to get the gripper's (x, y) in the robot's base
frame, pairing it with the clicked pixel.

After 4+ points spread across the table are collected, fits a
homography (cv2.findHomography) from pixel points to robot-frame
points and saves it to config.CALIBRATION_FILE. The table is assumed
to be roughly planar, so a 2D homography is sufficient -- z is not
part of the mapping.

Prerequisite: config.ROBOT_URDF_PATH must point at a real SO-101 URDF
file (see config.py for where to get one). If the arm has no lerobot
calibration yet, connecting here will walk you through lerobot's own
joint range-of-motion calibration wizard first.

Run with: python -m calibration.calibrate
Controls: click a table point and follow the terminal prompt, repeat
for 4+ points, then press 'f' to fit + save, or 'q' to quit without
saving.
"""

import os

import cv2
import numpy as np
from lerobot.model import RobotKinematics
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

from config import (
    CALIBRATION_FILE,
    ROBOT_EE_FRAME_NAME,
    ROBOT_ID,
    ROBOT_SERIAL_PORT,
    ROBOT_URDF_PATH,
    SERVO_IDS,
)
from perception.camera import close_camera, grab_frame, open_camera

_pending_click = None


def _on_mouse(event, x, y, flags, param) -> None:
    global _pending_click
    if event == cv2.EVENT_LBUTTONDOWN:
        _pending_click = (x, y)


def _read_gripper_xy(robot, kinematics: RobotKinematics) -> tuple[float, float]:
    """Read current joint angles and return the gripper's (x, y) via forward kinematics."""
    obs = robot.get_observation()
    joint_deg = np.array([obs[f"{name}.pos"] for name in SERVO_IDS], dtype=float)
    gripper_pose = kinematics.forward_kinematics(joint_deg)
    return float(gripper_pose[0, 3]), float(gripper_pose[1, 3])


def calibrate() -> None:
    global _pending_click

    if not os.path.isfile(ROBOT_URDF_PATH):
        raise FileNotFoundError(
            f"config.ROBOT_URDF_PATH ({ROBOT_URDF_PATH!r}) doesn't point to a real file. "
            "Download the SO-101 URDF from https://github.com/TheRobotStudio/SO-ARM100 "
            "(Simulation/SO101/so101_new_calib.urdf) and set ROBOT_URDF_PATH to your local copy."
        )

    robot = SO101Follower(SO101FollowerConfig(port=ROBOT_SERIAL_PORT, id=ROBOT_ID))
    kinematics = RobotKinematics(
        urdf_path=ROBOT_URDF_PATH,
        target_frame_name=ROBOT_EE_FRAME_NAME,
        joint_names=list(SERVO_IDS.keys()),
    )

    print("Connecting to arm (runs lerobot's joint calibration wizard if none is saved yet)...")
    robot.connect()

    # connect() ends by calling configure(), which re-enables torque after
    # writing PID coefficients. Disable it again so the arm can be jogged
    # by hand for the rest of this script -- we only ever read positions.
    robot.bus.disable_torque()

    pixel_points: list[tuple[int, int]] = []
    robot_points: list[tuple[float, float]] = []
    _pending_click = None

    window = "Calibration -- click a table point ('f' fit+save, 'q' quit)"
    cv2.namedWindow(window)
    cv2.setMouseCallback(window, _on_mouse)

    open_camera()
    try:
        while True:
            frame = grab_frame()
            for px, py in pixel_points:
                cv2.circle(frame, (px, py), 6, (0, 255, 0), 2)
            cv2.imshow(window, frame)
            key = cv2.waitKey(1) & 0xFF

            if _pending_click is not None:
                px, py = _pending_click
                _pending_click = None
                input(f"Jog the arm's gripper to pixel ({px}, {py}) on the table, then press ENTER...")
                rx, ry = _read_gripper_xy(robot, kinematics)
                pixel_points.append((px, py))
                robot_points.append((rx, ry))
                print(
                    f"Recorded point {len(pixel_points)}: "
                    f"pixel=({px}, {py}) -> robot=({rx:.4f}, {ry:.4f})"
                )

            if key == ord("f"):
                if len(pixel_points) < 4:
                    print(f"Need at least 4 points to fit a homography, have {len(pixel_points)}.")
                    continue
                break
            if key == ord("q"):
                print("Quit without saving.")
                pixel_points = []
                break
    finally:
        close_camera()
        cv2.destroyAllWindows()
        robot.disconnect()

    if len(pixel_points) < 4:
        return

    pixel_arr = np.array(pixel_points, dtype=np.float32)
    robot_arr = np.array(robot_points, dtype=np.float32)
    homography, _ = cv2.findHomography(pixel_arr, robot_arr)

    os.makedirs(os.path.dirname(CALIBRATION_FILE), exist_ok=True)
    np.save(CALIBRATION_FILE, homography)
    print(f"Saved homography ({len(pixel_points)} points) to {CALIBRATION_FILE}")


if __name__ == "__main__":
    calibrate()
