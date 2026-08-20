"""
Physical home-motion check.

Connects to the real arm (no dry-run), calls controller.home(), and
disconnects -- isolates just the home motion so you can watch it before
running a full pick/place sequence.

Run with: python -m test_home
"""

import time

from action.arm_control import ArmController, ARM_JOINT_NAMES

# Give the servos time to physically arrive before reading the "after"
# position -- send_action() only sets the goal and returns immediately.
_SETTLE_SECONDS = 2


def main() -> None:
    controller = ArmController(dry_run=False)
    controller.connect()
    try:
        print("Current joint degrees:", dict(zip(ARM_JOINT_NAMES, controller._current_arm_degrees())))
        print("Homing...")
        controller.home()
        time.sleep(_SETTLE_SECONDS)
        print("Joint degrees after home():", dict(zip(ARM_JOINT_NAMES, controller._current_arm_degrees())))
    finally:
        controller.disconnect()


if __name__ == "__main__":
    main()
