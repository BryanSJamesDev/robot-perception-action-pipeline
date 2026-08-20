"""
Central configuration for the cup-stacking robot demo.

Every module (perception, reasoning, action, calibration) should import
constants from here rather than hardcoding values, so the whole system
can be retuned from one place (new camera, new arm, new cup color, etc).
"""

# --- Camera ---
# Index passed to cv2.VideoCapture(). Run calibration/check the README
# "camera index check" step if 0 doesn't show the right device.
CAMERA_INDEX = 0
FRAME_WIDTH = 1280
FRAME_HEIGHT = 720

# --- Cup detection (HSV color thresholding) ---
# Each entry is a named color range: (H, S, V) lower/upper bounds for
# cv2.inRange(). Tune these live against your actual cups under your
# actual lighting with perception/cup_detection.py's debug_view().
#
# If a color's hue wraps past 180 (e.g. red sits at both ends of the hue
# circle), just set lower[0] > upper[0] -- detection handles the wrap.
CUP_COLOR_RANGES = {
    "blue": {
        "lower": (100, 120, 70),
        "upper": (130, 255, 255),
    },
}

# Minimum contour area (in pixels) to count as a detected cup, used to
# filter out noise/small blobs.
MIN_CUP_CONTOUR_AREA = 500

# Minimum (short side / long side) of a detected contour's bounding box
# for it to be considered "round enough" to be a cup, vs. noise or a
# stray rectangular blob. 1.0 = perfect square/circle bounding box.
CUP_MIN_CIRCULARITY = 0.7

# --- Robot arm (SO-ARM101 / Feetech servos via LeRobot) ---
# Serial port the arm's USB-to-serial adapter enumerates as. See README
# for how to find this on macOS/Linux.
ROBOT_SERIAL_PORT = "/dev/tty.usbmodem5A7A0187121"
ROBOT_BAUDRATE = 1_000_000

# Stable id passed to lerobot's robot config; determines the calibration
# cache filename (~/.cache/huggingface/lerobot/calibration/robots/
# so101_follower/<ROBOT_ID>.json) so calibration persists across runs.
ROBOT_ID = "so_arm101"

# Feetech servo IDs, one per joint. Names match lerobot's SO-101 follower
# joint naming (lerobot.robots.so_follower.SOFollower), which the
# SO-ARM101 uses.
SERVO_IDS = {
    "shoulder_pan": 1,
    "shoulder_lift": 2,
    "elbow_flex": 3,
    "wrist_flex": 4,
    "wrist_roll": 5,
    "gripper": 6,
}

# --- Calibration ---
# Path where the pixel-to-robot homography matrix is saved/loaded from.
CALIBRATION_FILE = "calibration/homography.npy"

# Local path to the SO-101/SO-ARM101 URDF, used by calibration/calibrate.py
# to turn joint angles into an end-effector (x, y, z) position via forward
# kinematics. Not bundled with lerobot -- download it from
# https://github.com/TheRobotStudio/SO-ARM100 (the file is at
# Simulation/SO101/so101_new_calib.urdf in that repo) and point this at
# your local copy.
ROBOT_URDF_PATH = "/Users/bryanjames/Downloads/Physical Sprint AI/so-arm100-repo/Simulation/SO101/so101_new_calib.urdf"

# Name of the end-effector frame in that URDF. Note: this is a link
# name, not the "gripper" jaw joint -- verified against the URDF at
# ROBOT_URDF_PATH, which defines "gripper_frame_link" via a fixed joint
# off of gripper_link.
ROBOT_EE_FRAME_NAME = "gripper_frame_link"

# --- Arm motion (action/arm_control.py) ---
# All (x, y, z) here are robot base-frame meters, in the same frame as
# calibration/pixel_to_robot.py's output and the URDF. These must be
# physically measured/verified against your actual arm, table, and
# cups -- there's no safe way to guess them from code alone.

# z at which the gripper closes around a cup sitting on the table.
CUP_PICK_Z = 0.05

# Extra height added above a pick/place z for the hover-before-descend
# and lift/retreat-after phases, so the gripper/cup clears other cups.
APPROACH_HEIGHT = 0.08

# Gripper joint position, 0-100 normalized (see the calibration file for
# the raw encoder range this maps to per calibration/pixel_to_robot.py's
# neighboring homography setup). Verify which end is actually open vs.
# closed on your hardware -- these may need to be swapped.
GRIPPER_OPEN_POS = 100
GRIPPER_CLOSED_POS = 0

# Joint degrees for home()'s safe rest position. 0 degrees on every
# joint corresponds to the "middle of range of motion" pose set during
# lerobot's calibration wizard, so all-zero is a reasonable default --
# but confirm it's actually collision-free for your mounting/workspace.
HOME_JOINT_DEGREES = {
    "shoulder_pan": 0.0,
    "shoulder_lift": 0.0,
    "elbow_flex": 0.0,
    "wrist_flex": 0.0,
    "wrist_roll": 0.0,
}

# --- Reasoning (Claude API) ---
# Model used for planning pick/place order. Uses ANTHROPIC_API_KEY from
# the environment; see README for setup.
CLAUDE_MODEL = "claude-sonnet-5"
