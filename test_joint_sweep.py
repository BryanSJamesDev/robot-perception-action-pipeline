"""
Physical per-joint range-of-motion sweep.

Connects to the real arm (no dry-run) and, one joint at a time in
SERVO_IDS order (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex,
wrist_roll, gripper), sends it to near its calibrated min, waits, then
near its calibrated max, waits, then back to center, before moving on
to the next joint. Watch each motor in turn to confirm it physically
sweeps its full calibrated range.

Bypasses ArmController/IK entirely -- this only needs raw per-motor
Goal_Position writes against each motor's own calibrated range, not
kinematics.

Run with: python -m test_joint_sweep
"""

import time

from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

from config import ROBOT_ID, ROBOT_SERIAL_PORT, SERVO_IDS

# Inset from the exact calibrated min/max so we don't drive straight
# into the mechanical hard-stop that the calibration sweep found.
_MARGIN_FRAC = 0.05
_HOLD_SECONDS = 1.5


def main() -> None:
    robot = SO101Follower(SO101FollowerConfig(port=ROBOT_SERIAL_PORT, id=ROBOT_ID))
    robot.connect()
    try:
        bus = robot.bus
        for name in SERVO_IDS:
            cal = robot.calibration[name]
            span = cal.range_max - cal.range_min
            near_min = int(cal.range_min + _MARGIN_FRAC * span)
            near_max = int(cal.range_max - _MARGIN_FRAC * span)
            center = int((cal.range_min + cal.range_max) / 2)

            print(f"--- Sweeping '{name}' (calibrated range {cal.range_min}-{cal.range_max}) ---")

            print(f"  {name} -> near min ({near_min})")
            bus.write("Goal_Position", name, near_min, normalize=False)
            time.sleep(_HOLD_SECONDS)

            print(f"  {name} -> near max ({near_max})")
            bus.write("Goal_Position", name, near_max, normalize=False)
            time.sleep(_HOLD_SECONDS)

            print(f"  {name} -> center ({center})")
            bus.write("Goal_Position", name, center, normalize=False)
            time.sleep(_HOLD_SECONDS)
    finally:
        robot.disconnect()


if __name__ == "__main__":
    main()
