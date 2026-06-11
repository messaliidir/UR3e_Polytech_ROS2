# Robotiq Camera Bridge

This ROS 2 package publishes the Robotiq Wrist Camera `current.jpg` HTTP endpoint as a ROS 2 image topic.

The camera endpoint used on this robot is:

```bash
http://192.168.0.5:4242/current.jpg?type=color
```

## Build

```bash
cd /home/idir/workspaces/UR3e_Polytech_ROS2
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select robotiq_camera_bridge
source install/setup.bash
```

## Run

```bash
ros2 launch robotiq_camera_bridge robotiq_camera_bridge.launch.py
```

Or run the node directly:

```bash
ros2 run robotiq_camera_bridge robotiq_camera_bridge --ros-args \
  -p camera_url:=http://192.168.0.5:4242/current.jpg?type=color \
  -p fps:=8.0 \
  -p frame_id:=robotiq_wrist_camera
```

## Topics

Default topics:

```bash
/image_raw
/camera_info
```

Use a namespace if you want explicit Robotiq topic names:

```bash
ros2 run robotiq_camera_bridge robotiq_camera_bridge --ros-args \
  -r __ns:=/robotiq_camera \
  -p camera_url:=http://192.168.0.5:4242/current.jpg?type=color
```

That publishes:

```bash
/robotiq_camera/image_raw
/robotiq_camera/camera_info
```

## View

```bash
ros2 run rqt_image_view rqt_image_view
```

Then select `/image_raw` or `/robotiq_camera/image_raw`.

## Notes

This is a polling bridge, not a true RTSP camera driver. The requested FPS is controlled by the `fps` parameter, but the real rate depends on the robot controller, network, PC load, and JPEG response time.

The default `CameraInfo` message has no calibration parameters. For metric vision, calibrate the camera and replace this with a real calibration file.
