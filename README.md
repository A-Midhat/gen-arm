# gen-arm

A simulation-first project for a custom 3D-printed robotic arm. So far, an Xbox controller can move the arm's five joints and open or close its gripper in MuJoCo. The scene includes a platform and a movable cube.

<img src="arm-preview.png" alt="MuJoCo preview of the robotic arm and gripper" width="420">

## Arm controls

* I am using XBOX controller (cuz it what I have currently >: )

| Joint or control | Motion | Xbox input |
| --- | --- | --- |
| Base yaw | Turns the arm left or right | Left stick sideways |
| Shoulder pitch | Raises or lowers the upper arm | Left stick up/down |
| Elbow pitch | Bends or straightens the arm at the elbow | Right stick up/down |
| Wrist pitch | Tilts the gripper up or down | LB / RB |
| Wrist roll | Twists the gripper around its forward axis | LT / RT |
| Gripper | Opens or closes the fingers | Hold B / A |

## Run

From the project root, set up the Python 3.12 environment with `uv` and check your controller inputs.

```bash
uv sync --locked
uv run --locked python scripts/read_gamepad.py
```

The arm scripts need the local model at `assets/custom_arm_preview/arm.xml` and the meshes it references. Those files are kept locally. With the model in place, run:

```bash
cd scripts
uv run --locked python jog_joints.py
uv run --locked python jog_gamepad.py
```

The first script moves the base and prints its angle. The second opens the viewer for Xbox control.

## Next

Add Cartesian gripper control with inverse kinematics, then record and replay pick-and-place demonstrations with LeRobot. Train and evaluate an ACT policy in simulation before moving the workflow to the physical arm.

## Credit

This project uses and adapts Emre Kalem's original arm model in MuJoCo for learning purposes only. [Robotic Arm with Servo & Arduino on MakerWorld](https://makerworld.com/en/models/1134925-robotic-arm-with-servo-arduino)
