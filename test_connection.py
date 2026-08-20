"""
Quick connectivity test for the SO-ARM101.

Connects to the arm over config.ROBOT_SERIAL_PORT via lerobot's
FeetechMotorsBus, reads the current raw position of every servo in
config.SERVO_IDS, prints them, and disconnects. Nothing else -- this
is just to confirm the port/wiring/servo IDs are correct before any
motion code in action/ gets written.

Run with: python -m test_connection
"""

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

from config import ROBOT_SERIAL_PORT, SERVO_IDS


def main() -> None:
    motors = {
        name: Motor(servo_id, "sts3215", MotorNormMode.RANGE_M100_100)
        for name, servo_id in SERVO_IDS.items()
    }
    bus = FeetechMotorsBus(port=ROBOT_SERIAL_PORT, motors=motors)

    bus.connect()
    try:
        # No calibration file yet, so read raw encoder ticks rather than
        # normalized positions.
        positions = bus.sync_read("Present_Position", normalize=False)
        for name in SERVO_IDS:
            print(f"{name}: {positions[name]}")
    finally:
        bus.disconnect()


if __name__ == "__main__":
    main()
