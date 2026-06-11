# UR3e Operator Interface

Desktop ROS 2 interface for:

- Robotiq Wrist Camera view on the right side.
- Robotiq Hand-E gripper OPEN/CLOSE controls on the left side.
- UR3e joint trajectory controls on the left side.

In the cleaned graph workspace, the operator executable starts two ROS nodes:

- `/ur3e_camera_viewer` subscribes to the wrist-camera image.
- `/ur3e_motion_controller` handles joint states, TCP pose, gripper calls, dashboard calls, and trajectory goals.

This keeps the camera and robot-control responsibilities separate in `rqt_graph`.

## Build

```bash
cd <your_ros2_workspace>
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select robotiq_camera_bridge ur3e_operator_interface
source install/setup.bash
```

## Run Only Camera + Gripper + Interface

Use this when the UR robot driver is already running in another terminal:

```bash
ros2 launch ur3e_operator_interface operator_interface.launch.py \
  robot_ip:=192.168.0.5 \
  camera_url:=http://192.168.0.5:4242/current.jpg?type=color
```

## Run Full System

Use this to launch the UR driver, gripper server, camera bridge, and interface together:

```bash
ros2 launch ur3e_operator_interface ur3e_full_operator.launch.py
```

The launch file uses the lab UR3e defaults:

- robot IP: `192.168.0.5`
- camera URL: `http://192.168.0.5:4242/current.jpg?type=color`
- calibration file: `config/ur3e_calibration.yaml`

These values can still be overridden from the command line if needed.

## Motion Modes

The interface supports two motion paths by default:

- `Send Joint Goal` uses `/scaled_joint_trajectory_controller/follow_joint_trajectory` with a duration.
- `Manual live`, `Send MoveJ Speed`, `Send MoveL Speed`, and `stopj` use direct URScript on `/urscript_interface/script_command`.

Direct URScript is enabled by default in the package launch files. To disable it explicitly:

```bash
ros2 launch ur3e_operator_interface ur3e_full_operator.launch.py \
  enable_direct_urscript:=false
```

TCP pose uses `/tcp_pose_broadcaster/pose` by default. To read TCP pose from TF instead:

```bash
ros2 launch ur3e_operator_interface ur3e_full_operator.launch.py \
  tcp_pose_source:=tf \
  tcp_parent_frame:=base \
  tcp_child_frame:=tool0
```

The full UR driver launch in this copied workspace also renames the displayed trajectory-until node to `/trajectory_monitor`.

## Expected ROS Interfaces

The interface uses:

```bash
/robotiq_camera/image_raw
/Robotiq_Gripper
/scaled_joint_trajectory_controller/follow_joint_trajectory
```

## Safety

Use slow motions and verify the robot workspace is clear before pressing `Send Joint Goal`.
The joint sliders command a real trajectory when the UR driver and controller are active.
