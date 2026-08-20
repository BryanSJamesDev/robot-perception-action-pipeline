# Cup-Stacking Robot Pipeline

A perception -> reasoning -> action pipeline for a cup-stacking robot:
a webcam detects cups, a homography maps pixel positions to robot
base-frame coordinates, an SO-ARM101 (LeRobot + Feetech servos) picks
and places them, and (eventually) Claude decides the pick/place order.

## Architecture

```
perception/   camera capture + cup detection (OpenCV)      -> pixel coords
calibration/  one-time pixel -> robot base-frame mapping    -> robot coords
reasoning/    Claude planner: cup positions + goal -> plan  -> ordered pick/place steps
action/       LeRobot SO-ARM101 motor control (IK + servo bus) -> executes each step
main.py       orchestrates the loop
```

## Status

- **perception/** — implemented and tuned against real cups/lighting
  (HSV color detection, contour filtering, live debug view + HSV
  picker). Hardware-verified.
- **calibration/** — implemented and hardware-verified. Pixel-to-robot
  homography fit via forward kinematics during manual jogging;
  sanity-checked against held-out points.
- **action/** — implemented and hardware-verified. IK-driven
  `move_to()`/`pick_at()`/`place_at()`/`home()`/`emergency_stop()`
  against the real arm, with a `--dry-run` mode and a set of standalone
  physical test scripts (below).
- **Not yet built:**
  - Camera-to-arm integration — perception, calibration, and action all
    work independently but aren't wired together into one live loop yet.
  - `reasoning/` — the Claude-based planner is still a docstring-only
    scaffold; no LLM planning exists yet.
  - `main.py` — the orchestration loop is a stub (`raise
    NotImplementedError`) pending the two items above.

## Setup

### 1. Virtual environment

`lerobot` requires Python 3.10+ (its kinematics extra needs 3.12). If
your default `python3` is older, install one via
[python.org](https://www.python.org/downloads/) or Homebrew
(`brew install python@3.12`) and use that binary below.

```bash
python3.12 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

### 2. Anthropic API key

The reasoning module reads `ANTHROPIC_API_KEY` from the environment —
never hardcode a key in `config.py` or anywhere else in the repo.

```bash
export ANTHROPIC_API_KEY=sk-ant-...
```

### 3. USB permissions for the Feetech serial port

The SO-ARM101's Feetech servo bus connects over USB-to-serial. Before
running anything in `action/`:

**macOS**

- Plug in the arm, then list serial devices:
  ```bash
  ls /dev/tty.usb*
  ```
- Note the device path (e.g. `/dev/tty.usbmodem58760431541`) and set it
  as `ROBOT_SERIAL_PORT` in `config.py`.
- No special permissions are usually needed on macOS, but if you get a
  permission error, check System Settings -> Privacy & Security for any
  blocked driver prompts (common with CH340/CP210x USB-serial chips —
  you may need to install the driver once).

**Linux**

- Find the device: `ls /dev/ttyUSB* /dev/ttyACM*`
- Add your user to the `dialout` group so you can access it without
  sudo:
  ```bash
  sudo usermod -aG dialout $USER
  ```
  Then log out and back in for the group change to take effect.
- Set the device path as `ROBOT_SERIAL_PORT` in `config.py`.

### 4. Camera index check

Webcams don't always enumerate as index 0, especially with a built-in
laptop camera also present. Check which index is your target camera:

```bash
python -c "
import cv2
for i in range(4):
    cap = cv2.VideoCapture(i)
    ok, _ = cap.read()
    print(i, 'available' if ok else 'unavailable')
    cap.release()
"
```

Set the working index as `CAMERA_INDEX` in `config.py`.

### 5. Get the SO-101 URDF

Needed for forward/inverse kinematics (`calibration/calibrate.py`,
`action/arm_control.py`). Not bundled with `lerobot` and not committed
to this repo (large binary mesh files) — clone it separately:

```bash
git clone https://github.com/TheRobotStudio/SO-ARM100.git so-arm100-repo
```

Then set in `config.py`:

```python
ROBOT_URDF_PATH = "<absolute path to this repo>/so-arm100-repo/Simulation/SO101/so101_new_calib.urdf"
```

`ROBOT_EE_FRAME_NAME` should be `"gripper_frame_link"` — verified
against this URDF's link names (the `"gripper"` joint itself is the
jaw, not the end-effector frame).

## Running each component

### Perception: tune cup color detection

With the camera and cups in front of you under actual lighting, run the
live debug view and adjust `CUP_COLOR_RANGES` in `config.py` until each
cup is detected cleanly:

```bash
python -m perception.cup_detection
```

A window opens showing the camera feed with a green circle + color
label on each detection. Press `q` to quit. If a cup isn't detected,
loosen its HSV range; if you get false positives, tighten it or raise
`MIN_CUP_CONTOUR_AREA` / `CUP_MIN_CIRCULARITY`.

Not sure what HSV values your cups actually are? Use the picker: it
opens the webcam and prints the BGR/HSV value under your cursor on
click.

```bash
python -m perception.hsv_picker
```

### Calibration: pixel -> robot mapping (physical, one-time)

Pixel-to-robot mapping requires physically jogging the arm to a set of
known points on the table and recording where they appear in the
camera frame. This step can't be automated.

```bash
python -m calibration.calibrate
```

- If the arm has no lerobot joint calibration yet, connecting will walk
  you through lerobot's own calibration wizard first (move to the
  middle of its range, then sweep each joint through its full range of
  motion) — this only happens once and is saved for reuse (outside this
  repo, in lerobot's own calibration cache).
- A window shows the live camera feed. Left-click a point on the table
  in the image, then follow the terminal prompt: physically jog the
  arm's gripper to that same physical point and press Enter. The
  script reads the arm's joint angles at that instant and computes the
  gripper's (x, y) via forward kinematics.
- Repeat for at least 4 points spread across the table (more points =
  a more robust fit). Press `f` to fit and save the homography to
  `calibration/homography.npy`, or `q` to quit without saving.

`calibration/homography.npy` is gitignored — it's specific to one exact
camera position/angle and table, so it isn't portable across setups and
must be regenerated with the command above on each new rig.

Once saved, `calibration/pixel_to_robot.py`'s `pixel_to_robot(x, y)`
loads that file and converts any camera pixel into robot base-frame
`(x, y)`. Sanity-check it against a point you didn't calibrate with:

```bash
python -m calibration.check_calibration
```

### Action: arm control

`action/arm_control.py`'s `ArmController` wraps lerobot's `SO101Follower`
(Feetech bus + calibration) and its placo-based `RobotKinematics` for
motion. lerobot doesn't ship an analytic IK solver for the SO-101 — the
only built-in option is placo's numerical IK
(`RobotKinematics.inverse_kinematics()`), which is what this uses; a
single call only takes one solver step, so `move_to()` loops it
internally (~5 iterations) until the position error is under 1mm.

`ArmController(dry_run=True)` still connects and reads the arm's real
position (so IK is seeded correctly), but logs every intended move
instead of writing it to the servos — use this to check a planner's
output without any risk of the arm actually moving. Try it standalone:

```bash
python -m action.arm_control --dry-run
```

`CUP_PICK_Z`, `APPROACH_HEIGHT`, `GRIPPER_OPEN_POS`/`GRIPPER_CLOSED_POS`,
and `HOME_JOINT_DEGREES` in `config.py` are physical placeholders —
measure/verify them against your actual arm, table, and cups before
running without `--dry-run`.

### Standalone hardware test scripts

Small real-hardware (no dry-run) scripts used to isolate and debug each
piece of arm behavior individually:

| Script | Checks |
|---|---|
| `python -m test_connection` | Bus connects and reads each servo's raw position. |
| `python -m test_gripper` | Opens then closes the gripper so you can confirm `GRIPPER_OPEN_POS`/`GRIPPER_CLOSED_POS` match reality. |
| `python -m test_home` | Just the `home()` motion, with before/after joint-degree read-back. |
| `python -m test_pick` | `home()` -> `pick_at()` at a real calibrated point -> holds so you can check the grasp -> `home()`. |
| `python -m test_joint_sweep` | Sweeps each of the 6 motors individually through its calibrated range, one at a time. |

## Running the full pipeline

```bash
python main.py
```

Not yet implemented — see **Status** above. `main.py` currently raises
`NotImplementedError`; the orchestration loop is pending `reasoning/`
and the camera-to-arm integration.
