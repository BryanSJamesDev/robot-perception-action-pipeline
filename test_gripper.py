"""
Physical gripper direction check.

Connects to the real arm (no dry-run) and sets the gripper to
config.GRIPPER_OPEN_POS, waits 2 seconds, then to
config.GRIPPER_CLOSED_POS, so you can watch which one actually opens
vs. closes the jaw and fix those constants in config.py if they're
swapped.

Run with: python -m test_gripper
"""

import time

from action.arm_control import ArmController
from config import GRIPPER_CLOSED_POS, GRIPPER_OPEN_POS


def main() -> None:
    controller = ArmController(dry_run=False)
    controller.connect()
    try:
        print(f"Setting gripper to GRIPPER_OPEN_POS ({GRIPPER_OPEN_POS})...")
        controller.robot.send_action({"gripper.pos": float(GRIPPER_OPEN_POS)})
        time.sleep(2)

        print(f"Setting gripper to GRIPPER_CLOSED_POS ({GRIPPER_CLOSED_POS})...")
        controller.robot.send_action({"gripper.pos": float(GRIPPER_CLOSED_POS)})
    finally:
        controller.disconnect()


if __name__ == "__main__":
    main()
