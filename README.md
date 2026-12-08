# Assignment 3 — Autonomous Pick-and-Place with Action Servers & Kinematics

## Team members
| 1 | Shahd Ahmed Abdelmaguid |9369 |
| 2 | Logina Alaa Mohamed | 9318 |
| 3 | Youssef Tharwat |9370 |
## Project overview

A four-joint simulated arm autonomously approaches a pick pose, closes its simulated gripper, moves to a drop pose and opens the gripper. The shared serial bridge drives two real servos from the arm trajectory. No manual GUI is required for the autonomous cycle.

## Geometry and kinematics

| Dimension | Assignment 2 | Assignment 3 |
| Base | 8 cm | 7.1 cm |
| L1 | 12 cm | 10 cm |
| L2 | 15 cm | 12.8 cm |
| L3 | 9 cm | 7 cm |
| End effector | 6 cm | 11 cm |

Assignment 3 uses a separate Xacro and kinematics implementation, preserving Assignment 1. FK computes the TCP position from joint angles; IK computes joint angles for target positions using geometric decomposition. The home FK result is (0.308, 0, 0.171) m. Orientation is optional in the handout; example goals use the identity quaternion. Arrival feedback is based on simulated joint states and FK, not physical servo measurements.

## Source layout

| Package/file | Role |
| arm_interfaces/action/PickAndPlace.action | Goal, result, feedback definition |
| arm_autonomy/forward_kinematics.py | FK |
| arm_autonomy/inverse_kinematics.py | IK |
| arm_autonomy/fk_verification.py, ik_verification.py | Numerical checks |
| arm_autonomy/arm_motion.py, arm_motion_test.py | Arm trajectories and testing |
| arm_autonomy/gripper_control.py, gripper_control_test.py | Simulated gripper control and testing |
| arm_autonomy/pick_and_place_server.py | Action server and state machine |
| arm_autonomous_simulation | Separate Xacro, world, controller YAML, RViz and launch files |
| arm_hardware | Shared serial bridge |

Python modules are inside their package's inner Python directory. Include all package metadata, resource markers, launch and config files. Keep the other workspace packages if needed for dependencies or the combined repository.

## ROS interfaces

| Interface | Type / purpose |
|---|---|
| /pick_and_place | arm_interfaces/action/PickAndPlace |
| /arm_controller/joint_trajectory | trajectory_msgs/msg/JointTrajectory |
| /gripper_controller/joint_trajectory | trajectory_msgs/msg/JointTrajectory |
| /joint_states | sensor_msgs/msg/JointState |

Action definition:
```text
geometry_msgs/Pose pick_pose
geometry_msgs/Pose drop_pose
---
bool success
---
int32 distance
int8 status
```
Feedback distance is Euclidean distance in mm; status 0–3 represents approach, grip, transport and release. The gripper uses two simulated finger joints. A physical gripper is not implemented.

## Environment and build

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (Ogre rendering for VMware), RViz2, Python 3, colcon, xacro, ros_gz_sim, ros_gz_bridge, gz_ros2_control, ros2_control, ros2_controllers, robot_state_publisher, Tkinter (manual GUI), pyserial and NumPy (autonomy). Arduino IDE and Arduino Servo library are needed to upload firmware. Install ROS Jazzy first; from the cloned repository root (the workspace):

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install python3-rosdep python3-colcon-common-extensions python3-serial python3-tk python3-numpy ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro
# If rosdep has never been initialized: sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```
The run commands below assume the repository is located at `~/robotic_arm_ws`. Build once after cloning or changing code. Source both environments in every new terminal. Do not run both assignments at the same time.

## Hardware and transport

Arduino Nano, two SG90 servos, USB serial at 115200 baud, external regulated 5 V supply sized for both servos (2–3 A recommended), common ground. Keep Arduino IDE/Serial Monitor closed during ROS operation. Attach USB to Ubuntu in VMware. Verify the port using `ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null`; substitute the actual port if different.

| Connection | Destination |
| Nano D9 | Servo 1 signal (joint1/base) |
| Nano D10 | Servo 2 signal (joint2/shoulder) |
| External +5 V | Both servo red wires |
| External GND | Both servo ground wires and Nano GND |
| Nano USB | PC/Ubuntu (serial and board power) |

Do not connect the external positive rail to the USB-powered Nano 5 V pin. Upload `firmware/arm_firmware/arm_firmware.ino` once using the correct Nano board/processor/port. `firmware/servo_test/servo_test.ino` is an optional standalone test, not the operating firmware.

The bridge subscribes to `/arm_controller/joint_trajectory` (single-point JointTrajectory), extracts joint1 and joint2, converts radians to degrees, applies direction and 90° offset, rounds and clamps to 0–180°. The firmware interpolates the target over 500–10000 ms. CSV ASCII format is `servo1,servo2,duration_ms` followed by newline; e.g. `120,90,500`. PING/READY checks connectivity; ACK confirms acceptance and DONE confirms completion of the programmed movement, not measured shaft position. STOP interrupts interpolation. The real prototype has no ROS position feedback; `/joint_states` comes from simulation. Physical angles and safe endpoints are not calibrated; avoid mechanical stops, disconnect power if stalled. The two-servo prototype does not reproduce all simulated degrees of freedom.
## Run Assignment 3 (Lab 3)

**Terminal 1 — choose one mode only.** Simulation only:

```bash
cd ~/robotic_arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch arm_autonomous_simulation autonomous_system.launch.py
```
Simulation + hardware:

```bash
cd ~/robotic_arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch arm_autonomous_simulation autonomous_hardware.launch.py port:=/dev/ttyUSB0 dry_run:=false
```
Dry-run (no Arduino):

```bash
cd ~/robotic_arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch arm_autonomous_simulation autonomous_hardware.launch.py dry_run:=true
```
Wait for controllers and action server; ensure Gazebo is playing. For hardware mode check Arduino connected/bridge ready.

**Terminal 2 — commands** (keep Terminal 1 running):

```bash
cd ~/robotic_arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 action list -t
ros2 control list_controllers
```
Send the assignment PDF example goal (positions in metres):

```bash
ros2 action send_goal /pick_and_place \
  arm_interfaces/action/PickAndPlace \
  "{pick_pose: {position: {x: 0.1, y: 0.0, z: 0.2},
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}},
    drop_pose: {position: {x: 0.2, y: 0.1, z: 0.05},
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}" --feedback
```
Expected feedback: 0 move to pick, 1 close gripper, 2 move to drop, 3 open gripper; distance in mm; expected result `success: true` and `SUCCEEDED`. Physical joint1 and joint2 follow arm trajectories. Wait for the action to finish before sending manual commands below.

Return arm to HOME (all four joints zero, physical servos 90°):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: ['joint1', 'joint2', 'joint3', 'joint4'], points: [{positions: [0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 2, nanosec: 0}}]}"
```
Open simulated gripper (each finger 20 mm):

```bash
ros2 topic pub --once /gripper_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: ['gripper_left_joint', 'gripper_right_joint'], points: [{positions: [0.02, 0.02], time_from_start: {sec: 2, nanosec: 0}}]}"
```
Close simulated gripper:

```bash
ros2 topic pub --once /gripper_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: ['gripper_left_joint', 'gripper_right_joint'], points: [{positions: [0.0, 0.0], time_from_start: {sec: 2, nanosec: 0}}]}"
```
Alternative existing gripper test executable (cycles through several openings):

```bash
ros2 run arm_autonomy gripper_control_test
```
Manual hardware joint demonstration, with simulation following: joint1 +30° then joint2 +30° (radians), one command at a time:

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: ['joint1', 'joint2', 'joint3', 'joint4'], points: [{positions: [0.523599, 0.0, 0.0, 0.0], time_from_start: {sec: 2, nanosec: 0}}]}"
```

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: ['joint1', 'joint2', 'joint3', 'joint4'], points: [{positions: [0.0, 0.523599, 0.0, 0.0], time_from_start: {sec: 2, nanosec: 0}}]}"
```
Return home using the earlier command. Manual gripper commands affect simulation only. Do not send manual arm/gripper commands during an active autonomous goal. Stop Terminal 1 with Ctrl+C before switching assignments.
## Verification and limitations

FK and IK verification executables are available (`ros2 run arm_autonomy fk_verification` and `ros2 run arm_autonomy ik_verification`). The team should retain the final action result and feedback logs as demonstration evidence. Full physical Cartesian pick-and-place is not claimed: only joint1 and joint2 are actuated on the prototype. The independent raw gripper CLI commands above are derived from the existing gripper controller interface; the existing test executable is the previously tested route.

## References

- ROS 2 Jazzy documentation: https://docs.ros.org/en/jazzy/
- Gazebo Harmonic: https://gazebosim.org/docs/harmonic/
- Arduino Servo library: https://docs.arduino.cc/libraries/servo/
- Course handout: lab3_assignment (1).pdf
