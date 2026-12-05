# ROS 2 Jazzy Workspace (`ros2_ws`)

Host-side visualization, motion planning, and UDP bridge workspace targeting **Ubuntu 24.04 LTS**, **ROS 2 Jazzy Jalisco**, and **MoveIt 2**.

---

## Packages

| Package | Purpose | Status |
| :--- | :--- | :--- |
| [`src/arm_description`](src/arm_description/) | Xacro/URDF model, RViz config, and `ros2_control` YAML | Active |
| [`src/arm_moveit_config`](src/arm_moveit_config/) | SRDF, OMPL/Pilz planners, MoveIt Servo config, pick-and-place & keyboard teleop scripts | Active |
| [`src/arm_hardware`](src/arm_hardware/) | Custom C++ `ros2_control` `SystemInterface` UDP driver (`192.168.4.1:8888` / `protocol.h`) | Marked with [`COLCON_IGNORE`](src/arm_hardware/COLCON_IGNORE) |

> **Why `COLCON_IGNORE` is present:** [`src/arm_hardware/COLCON_IGNORE`](src/arm_hardware/COLCON_IGNORE) temporarily skips building the physical UDP hardware plugin during RViz2/MoveIt 2 mock-hardware testing. Remove that file when ready to build and test live UDP control against the ESP32-S3-CAM.

---

## Build Instructions

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

*(Note: Build artifacts in `ros2_ws/build/`, `ros2_ws/install/`, and `ros2_ws/log/` are gitignored.)*

---

## Launch & Demo Commands

### 1. Visualize URDF in RViz2 (Joint State Sliders)
```bash
ros2 launch arm_description view_arm.launch.py
```

### 2. MoveIt 2 + `ros2_control` Mock Hardware Demo
```bash
ros2 launch arm_moveit_config moveit_rviz.launch.py
```

In a second sourced terminal, run the simulated tomato pick-and-place sequence (`Approach -> Grasp -> Lift -> Bin Transfer -> Release -> Home`):
```bash
ros2 run arm_moveit_config pick_and_place_demo.py
```

### 3. Real-Time Cartesian Jogging (MoveIt Servo)
Terminal 1 (Servo node):
```bash
ros2 launch arm_moveit_config servo.launch.py
```
Terminal 2 (Keyboard twist publisher: `W/S/A/D/R/F/Q/E`, `SPACE` to stop):
```bash
ros2 run arm_moveit_config teleop_keyboard_servo.py
```

