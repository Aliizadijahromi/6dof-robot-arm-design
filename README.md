# 6-DoF Robot Arm in ROS 2

A 6-degree-of-freedom articulated arm with a cutting tool, modeled from scratch with Denavit–Hartenberg (DH) parameters and visualized in ROS 2.

**Status:** in progress (December 2026 – January 2027)

## What works now

- **Forward kinematics in Python** (`fk.py`): joint angles → position of the tool tip, built from 4×4 homogeneous transforms chained joint by joint.
- **Inverse kinematics in Python** (`ik.py`): target tool pose → joint angles, solved in closed form by splitting the arm at its spherical wrist (wrist centre position from J1–J3, tool orientation from J4–J6). Returns every solution inside the joint limits (up to 8: shoulder front/back, elbow up/down, wrist flip) and handles the wrist singularity (J5 = 0).
- **IK tests:** round trip FK → IK → FK on 10 000 random poses inside the joint limits: every pose solved, worst error below 1e-9 mm; out-of-reach targets return no solution.
- **Hand-checked tests:** three poses whose tool-tip positions can be worked out on paper; the code matches all of them.
- **URDF robot model** (`arm.urdf`) with the same dimensions and joint axes as the DH table.
- **RViz visualization** (`display.launch.py`): the arm in 3D with one slider per joint.

## Robot design

| Joint | Role | d (m) | a (m) | α |
|---|---|---|---|---|
| J1 | Base rotation | 0.30 | 0 | 90° |
| J2 | Shoulder | 0 | 0.40 | 0° |
| J3 | Elbow | 0 | 0 | −90° |
| J4 | Wrist roll | 0.40 | 0 | −90° |
| J5 | Wrist pitch | 0 | 0 | 90° |
| J6 | Tool roll | 0.10 | 0 | 0° |

Base 0.30 m, upper arm 0.40 m, forearm 0.35 m plus a 0.05 m wrist yoke (elbow to wrist centre 0.40 m, matching the SolidWorks parts), cutting tool 0.10 m. At zero pose the tool tip is at x = 0.40 m, z = 0.80 m.

## Run it

Tested on Ubuntu 24.04 (WSL2) with ROS 2 Jazzy.

```bash
# Forward kinematics tests
python3 fk.py

# Inverse kinematics tests
python3 ik.py

# 3D view with joint sliders
sudo apt install -y ros-jazzy-joint-state-publisher-gui
ros2 launch display.launch.py
```

## Next steps

- [x] Inverse kinematics (target pose → joint angles)
- [ ] Hand-gesture teleoperation with a webcam (MediaPipe + OpenCV)
- [ ] Demo video
