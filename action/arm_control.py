"""
SO-ARM101 motor control via lerobot.

Wraps lerobot's SO101Follower robot (Feetech servo bus + calibration)
and its placo-based RobotKinematics (the same forward/inverse
kinematics solver used by calibration/calibrate.py) to move the arm
through pick/place motions from robot base-frame coordinates.

lerobot ships two IK paths: an analytic solver isn't provided for the
SO-101 -- the only built-in option is placo's numerical IK via
RobotKinematics.inverse_kinematics(), which is what this module uses.

The gripper joint is deliberately excluded from the kinematics chain
used for IK: on the SO-101 URDF, ROBOT_EE_FRAME_NAME ("gripper_frame_link")
is a fixed sibling of the gripper's revolute jaw joint, not a child of
it, so the jaw angle has no effect on end-effector position and is
controlled directly instead (0-100 normalized, not degrees).

With dry_run=True, connect() and reads still talk to the real bus (so
IK is seeded from the arm's actual current pose), but every method that
would otherwise move the arm logs the intended action instead of
writing to the servos.
"""

import logging
import time

import numpy as np
from lerobot.model import RobotKinematics
from lerobot.motors.feetech import OperatingMode
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

from config import (
    APPROACH_HEIGHT,
    CUP_PICK_Z,
    GRIPPER_CLOSED_POS,
    GRIPPER_OPEN_POS,
    HOME_JOINT_DEGREES,
    ROBOT_EE_FRAME_NAME,
    ROBOT_ID,
    ROBOT_SERIAL_PORT,
    ROBOT_URDF_PATH,
    SERVO_IDS,
)

logger = logging.getLogger(__name__)

# The 5 arm joints, in a fixed order, excluding the gripper jaw (see
# module docstring for why the gripper is handled separately).
ARM_JOINT_NAMES = [name for name in SERVO_IDS if name != "gripper"]

# RobotKinematics.inverse_kinematics() takes a single Gauss-Newton step
# per call rather than iterating to convergence -- it's designed to be
# called every tick of a continuous teleop loop, using each result as
# the next call's seed. For one-shot "move to this point" targets, we
# have to replicate that loop ourselves: verified empirically that
# feeding the result back in as the next seed converges to <1mm error
# within ~5 calls for reachable points.
_IK_MAX_ITERS = 20
_IK_POSITION_TOLERANCE_M = 0.001


class ArmController:
    def __init__(self, dry_run: bool = False):
        self.dry_run = dry_run
        self.robot = SO101Follower(SO101FollowerConfig(port=ROBOT_SERIAL_PORT, id=ROBOT_ID))
        self.kinematics = RobotKinematics(
            urdf_path=ROBOT_URDF_PATH,
            target_frame_name=ROBOT_EE_FRAME_NAME,
            joint_names=ARM_JOINT_NAMES,
        )

    def connect(self) -> None:
        self.robot.connect()
        if self.dry_run:
            # We'll never call send_action() in dry-run mode, so don't
            # leave the arm locked in position for the rest of the run.
            self.robot.bus.disable_torque()

    def disconnect(self) -> None:
        self.robot.disconnect()

    def _current_arm_degrees(self) -> np.ndarray:
        obs = self.robot.get_observation()
        return np.array([obs[f"{name}.pos"] for name in ARM_JOINT_NAMES], dtype=float)

    def move_to(self, x: float, y: float, z: float, gripper_state: float | None = None) -> dict:
        """Move the end effector to a robot-frame (x, y, z), in meters. Optionally set the gripper (0-100)."""
        target_pose = np.eye(4)
        target_pose[:3, 3] = [x, y, z]

        # position_weight/orientation_weight=0.0: we only care about
        # reaching the target point, not a specific gripper orientation --
        # this hasn't been physically verified for a particular grasp
        # approach angle.
        target_deg = self._current_arm_degrees()
        for _ in range(_IK_MAX_ITERS):
            target_deg = self.kinematics.inverse_kinematics(
                target_deg, target_pose, position_weight=1.0, orientation_weight=0.0
            )
            reached = self.kinematics.forward_kinematics(target_deg)
            if np.linalg.norm(reached[:3, 3] - target_pose[:3, 3]) < _IK_POSITION_TOLERANCE_M:
                break
        else:
            logger.warning(
                "IK for (x=%.4f, y=%.4f, z=%.4f) didn't converge within %d iterations "
                "(position may be unreachable)",
                x,
                y,
                z,
                _IK_MAX_ITERS,
            )

        print(f"[move_to debug] IK solver output: {dict(zip(ARM_JOINT_NAMES, target_deg))}")

        action = {f"{name}.pos": float(deg) for name, deg in zip(ARM_JOINT_NAMES, target_deg)}
        if gripper_state is not None:
            action["gripper.pos"] = float(gripper_state)

        print(f"[move_to debug] action sent to send_action(): {action}")

        if self.dry_run:
            logger.info("[dry-run] move_to(x=%.4f, y=%.4f, z=%.4f, gripper=%s) -> %s", x, y, z, gripper_state, action)
            return action

        # DEBUG: raw servo tick each joint's degree value converts to,
        # replicating FeetechMotorsBus._unnormalize()'s DEGREES formula
        # exactly (so this matches what actually gets written). Unlike
        # its RANGE_0_100/RANGE_M100_100 branches, the DEGREES branch does
        # NOT clamp to [range_min, range_max] before converting -- an
        # out-of-range raw tick is computed and written as-is.
        bus = self.robot.bus
        calibration = self.robot.calibration
        target_ticks: dict[str, int] = {}
        for name in ARM_JOINT_NAMES:
            deg = action[f"{name}.pos"]
            cal = calibration[name]
            mid = (cal.range_min + cal.range_max) / 2
            max_res = bus.model_resolution_table[bus.motors[name].model] - 1
            raw_tick = int((deg * max_res / 360) + mid)
            target_ticks[name] = raw_tick
            in_range = cal.range_min <= raw_tick <= cal.range_max
            flag = "" if in_range else "  *** OUTSIDE CALIBRATED RANGE -- firmware may silently clamp/ignore this ***"
            print(
                f"[move_to debug] {name}: deg={deg:.2f} -> raw_tick={raw_tick} "
                f"(calibrated {cal.range_min}-{cal.range_max}){flag}"
            )

        if "gripper.pos" in action:
            gripper_val = action["gripper.pos"]
            cal = calibration["gripper"]
            drive_mode = bus.apply_drive_mode and cal.drive_mode
            val = 100 - gripper_val if drive_mode else gripper_val
            bounded_val = min(100.0, max(0.0, val))
            target_ticks["gripper"] = int((bounded_val / 100) * (cal.range_max - cal.range_min) + cal.range_min)

        # DEBUG: write each joint individually via bus.write() instead of
        # robot.send_action()'s bulk bus.sync_write(). sync_write's
        # protocol never solicits a per-motor status packet, so an
        # individual servo rejecting a value is invisible to it -- it's
        # not being caught and swallowed, it's simply never reported.
        # write() does solicit a status packet and raises on a per-motor
        # failure, so any silent rejection should surface here instead.
        for name in ARM_JOINT_NAMES:
            try:
                bus.write("Goal_Position", name, action[f"{name}.pos"], normalize=True)
            except (RuntimeError, ConnectionError) as e:
                print(f"[move_to debug] write() ERROR on '{name}': {e}")
        if "gripper.pos" in action:
            try:
                bus.write("Goal_Position", "gripper", action["gripper.pos"], normalize=True)
            except (RuntimeError, ConnectionError) as e:
                print(f"[move_to debug] write() ERROR on 'gripper': {e}")

        # DEBUG: read back where each of the 6 servos actually ended up
        # after settling, and compare to what was commanded. A large
        # delta on a joint that took an in-range, error-free write points
        # at something downstream of software entirely (torque/power,
        # mechanical binding, a stuck/miswired servo, Operating_Mode not
        # actually POSITION, etc).
        time.sleep(0.75)
        actual_ticks = bus.sync_read("Present_Position", normalize=False)
        print("[move_to debug] read-back after 0.75s settle:")
        for name in SERVO_IDS:
            actual = actual_ticks.get(name)
            target = target_ticks.get(name)
            if target is None:
                print(f"[move_to debug]   {name}: actual_tick={actual} (not commanded this call)")
                continue
            delta = actual - target
            flag = "" if abs(delta) <= 20 else "  *** DID NOT REACH TARGET ***"
            print(f"[move_to debug]   {name}: target_tick={target} actual_tick={actual} delta={delta}{flag}")

        return action

    def _debug_print_motor_health(self) -> None:
        """
        DEBUG: per-motor Operating_Mode and Torque_Enable, read one motor
        at a time via bus.read() rather than bus.sync_read(). sync_read's
        protocol only confirms the overall bus transaction succeeded, not
        that each individual motor actually responded -- a non-responding
        motor's slot can come back stale without raising anything. read()
        does a real per-motor request/response and raises on that motor's
        failure specifically, so it's the more trustworthy read for a
        one-off diagnostic like this.
        """
        bus = self.robot.bus
        print("[pick_at debug] motor health check (Operating_Mode, Torque_Enable):")
        for name in SERVO_IDS:
            try:
                op_mode_raw = bus.read("Operating_Mode", name, normalize=False)
                try:
                    op_mode = OperatingMode(op_mode_raw).name
                except ValueError:
                    op_mode = f"UNKNOWN({op_mode_raw})"
            except (RuntimeError, ConnectionError) as e:
                op_mode = f"READ ERROR: {e}"

            try:
                torque_enable = bus.read("Torque_Enable", name, normalize=False)
            except (RuntimeError, ConnectionError) as e:
                torque_enable = f"READ ERROR: {e}"

            flags = []
            if op_mode != "POSITION":
                flags.append("*** NOT POSITION MODE ***")
            if torque_enable != 1:
                flags.append("*** TORQUE NOT ENABLED ***")
            flag_str = "  " + " ".join(flags) if flags else ""

            print(f"[pick_at debug]   {name}: Operating_Mode={op_mode}  Torque_Enable={torque_enable}{flag_str}")

    def pick_at(self, x: float, y: float) -> None:
        """Move above (x, y), descend to CUP_PICK_Z, close the gripper, and lift."""
        if not self.dry_run:
            self._debug_print_motor_health()

        approach_z = CUP_PICK_Z + APPROACH_HEIGHT
        self.move_to(x, y, approach_z, gripper_state=GRIPPER_OPEN_POS)
        self.move_to(x, y, CUP_PICK_Z, gripper_state=GRIPPER_OPEN_POS)
        self.move_to(x, y, CUP_PICK_Z, gripper_state=GRIPPER_CLOSED_POS)
        self.move_to(x, y, approach_z, gripper_state=GRIPPER_CLOSED_POS)

    def place_at(self, x: float, y: float, z: float) -> None:
        """Move above (x, y), descend to z, open the gripper, and retreat."""
        approach_z = z + APPROACH_HEIGHT
        self.move_to(x, y, approach_z, gripper_state=GRIPPER_CLOSED_POS)
        self.move_to(x, y, z, gripper_state=GRIPPER_CLOSED_POS)
        self.move_to(x, y, z, gripper_state=GRIPPER_OPEN_POS)
        self.move_to(x, y, approach_z, gripper_state=GRIPPER_OPEN_POS)

    def home(self) -> dict:
        """Return the arm to its safe rest position (HOME_JOINT_DEGREES)."""
        action = {f"{name}.pos": deg for name, deg in HOME_JOINT_DEGREES.items()}

        if self.dry_run:
            logger.info("[dry-run] home() -> %s", action)
            return action

        return self.robot.send_action(action)

    def emergency_stop(self) -> None:
        """
        Immediately zero Goal_Velocity on every servo, freezing the arm in
        place. This halts the position-mode motion profile without
        disabling torque, so the arm stays where it is instead of going
        limp under gravity. If you instead want the arm to go fully limp,
        call self.robot.bus.disable_torque() separately.
        """
        logger.warning("EMERGENCY STOP -- zeroing Goal_Velocity on all servos")

        if self.dry_run:
            logger.info("[dry-run] emergency_stop() -- no bus write sent")
            return

        self.robot.bus.sync_write("Goal_Velocity", 0, normalize=False)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Standalone smoke test for ArmController.")
    parser.add_argument(
        "--dry-run", action="store_true", help="Log intended moves instead of commanding the arm."
    )
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO)

    # Real calibration point 1 from calibration/calibrate.py's saved
    # homography (pixel_to_robot.py output), not an arbitrary guess.
    # Picking and placing at the same (x, y) is still a valid smoke test
    # of the code path -- swap in a second calibrated point here if you
    # want a more realistic two-location demo.
    _DEMO_X, _DEMO_Y = 0.3514, -0.0676

    controller = ArmController(dry_run=args.dry_run)
    controller.connect()
    try:
        controller.home()
        if args.dry_run:
            # Only demoed in dry-run: CUP_PICK_Z is our best guess at
            # cup height on the table, not a verified-safe target for
            # real hardware -- pick_at/place_at add APPROACH_HEIGHT
            # clearance internally.
            controller.pick_at(_DEMO_X, _DEMO_Y)
            controller.place_at(_DEMO_X, _DEMO_Y, CUP_PICK_Z)
    finally:
        controller.disconnect()
