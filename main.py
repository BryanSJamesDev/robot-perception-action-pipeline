"""
Orchestrates the perceive -> reason -> act loop for the cup-stacking demo.

Will implement, once the individual modules are filled in:

1. perception.camera.grab_frame() -- capture a frame from the webcam
2. perception.cup_detection -- detect cups in the frame (pixel coords)
3. calibration.pixel_to_robot -- convert each cup's pixel coords to
   robot base-frame coords using the saved homography
4. reasoning.planner -- send cup positions + goal ("stack all cups") to
   Claude, get back an ordered pick/place plan
5. action.arm_control -- execute each pick/place step in the plan on
   the SO-ARM101

Run with: python main.py
"""

def main() -> None:
    raise NotImplementedError("Perceive -> reason -> act loop not yet implemented.")


if __name__ == "__main__":
    main()
