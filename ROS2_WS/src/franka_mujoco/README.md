# franka_mujoco — Franka Emika Panda Dual Arm Teleoperation via Laptop Camera

Real-time teleoperation of two Franka Emika Panda arms simulated in MuJoCo,
controlled by hand gestures captured from a laptop webcam (MediaPipe).
Inverse kinematics is solved by MoveIt's `/compute_ik` service.

---

## Demonstration Video

https://youtu.be/ezbFF_NoS7c?si=yoUWZUNNLW79YdX0

---

## Prerequisites

- Ubuntu 22.04
- ROS 2 Humble
- Python 3.10+
- A webcam accessible at `/dev/video0`(default) or an external stream URL

---

## Installation

### MoveIt 2

```bash
sudo apt install -y \
  ros-humble-moveit \
  ros-humble-moveit-resources-panda-moveit-config \
  ros-humble-moveit-ros-planning-interface \
  ros-humble-moveit-kinematics \
  ros-humble-launch-ros \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  python3-rosdep2
```

### Python Dependencies

```bash
pip3 install mujoco mediapipe opencv-python numpy
```

> If `opencv-python` conflicts with your system packages, use `opencv-python-headless` instead.

### Build the Workspace

```bash
cd ~/ROS2_WS
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Add to `.bashrc` so every new terminal is ready:

```bash
echo "source ~/ROS2_WS/install/setup.bash" >> ~/.bashrc
```

---

## Running

### Local webcam (default)

```bash
ros2 launch franka_mujoco franka_teleop.launch.py
```

### External camera stream

```bash
ros2 launch franka_mujoco franka_teleop.launch.py stream_url:=<your_stream_url>
```

### Adjust MoveIt startup delay (slower machines)

```bash
ros2 launch franka_mujoco franka_teleop.launch.py moveit_delay:=10.0
```

### Combined example

```bash
ros2 launch franka_mujoco franka_teleop.launch.py \
  stream_url:=<your_stream_url> \
  moveit_delay:=10.0
```

---

## Running Nodes Individually

**Terminal 1 — MoveIt:**
```bash
ros2 launch moveit_resources_panda_moveit_config demo.launch.py
```

**Terminal 2 — MuJoCo Simulation:**
```bash
ros2 run franka_mujoco franka_mujoco_node
```

**Terminal 3 — IK Node:**
```bash
ros2 run franka_mujoco moveit_dual_ik_node
```

**Terminal 4 — Camera / Perception (local):**
```bash
ros2 run franka_mujoco perception_control_node
```

**Terminal 4 — Camera / Perception (stream):**
```bash
ros2 run franka_mujoco perception_control_node \
  --ros-args -p stream_url:=<your_stream_url>
```

---

## Camera Setup

The perception node tries the local camera at index 0 first.
If `stream_url` is provided (either via launch arg or ROS parameter), it opens
that URL directly — no interactive prompt.

Check your camera index:

```bash
v4l2-ctl --list-devices
```

If your built-in camera is at a different index (e.g. `/dev/video2`), edit
`perception_control_node.py`:

```python
self.cap = cv2.VideoCapture(2, cv2.CAP_V4L2)
```

---

## Hand Gesture Control Guide

Hold both hands in view of the webcam. The midpoint between your **index fingertip**
and **thumb tip** maps to the arm's end-effector position.

| Gesture | Effect |
|---|---|
| Move **left hand** pinch midpoint | Left arm X / Z position |
| Move **right hand** pinch midpoint | Right arm X / Z position |
| Pinch closed (index–thumb dist < 5%) | Close gripper |
| Open hand | Open gripper |
| Rotate the index–thumb line clockwise and anticlockwise for right and left hand respectively | Rotates end-effector (joint 7) |

---

## Package Structure

```
franka_mujoco/
├── franka_emika_panda/             # MuJoCo Dual Arm MJCF models
│   ├── dual_arm_scene.xml
│   ├── panda_left.xml
│   ├── panda_right.xml
│   └── assets/
├── franka_mujoco/
│   ├── franka_mujoco_node.py       # MuJoCo simulation + viewer
│   ├── moveit_dual_ik_node.py      # IK bridge
│   └── perception_control_node.py  # Webcam → MediaPipe → /ee_target
├── launch/
│   └── franka_teleop.launch.py
├── setup.py
└── package.xml
```

---

## Troubleshooting

**`/compute_ik` service not found**
Increase the MoveIt delay or verify it is running:
```bash
ros2 launch franka_mujoco franka_teleop.launch.py moveit_delay:=12.0
ros2 service list | grep compute_ik
```

**Stream URL not opening**
Verify the stream is reachable from the browser

---