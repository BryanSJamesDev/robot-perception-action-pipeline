"""
Physical pick check.

Connects to the real arm (no dry-run), homes, calls
controller.pick_at(0.3514, -0.0676) -- real calibration point 1 -- holds
position for a few seconds so you can see whether it actually grabbed
the cup, then homes again before disconnecting.

Run with: python -m test_pick
"""

import time

from action.arm_control import ArmController

# Real calibration point 1 (same point used in action/arm_control.py's
# own --dry-run demo).
_PICK_X, _PICK_Y = 0.3514, -0.0676

_HOLD_SECONDS = 5


def main() -> None:
    controller = ArmController(dry_run=False)
    controller.connect()
    try:
        print("Homing...")
        controller.home()

        print(f"Picking at ({_PICK_X}, {_PICK_Y})...")
        controller.pick_at(_PICK_X, _PICK_Y)

        print(f"Holding for {_HOLD_SECONDS}s -- check whether the cup was grabbed...")
        time.sleep(_HOLD_SECONDS)

        print("Homing...")
        controller.home()
    finally:
        controller.disconnect()


if __name__ == "__main__":
    main()
