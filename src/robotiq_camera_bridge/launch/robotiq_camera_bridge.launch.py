from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    camera_url = LaunchConfiguration('camera_url')
    fps = LaunchConfiguration('fps')
    frame_id = LaunchConfiguration('frame_id')

    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_url',
            default_value='http://192.168.0.5:4242/current.jpg?type=color',
            description='Robotiq Wrist Camera current.jpg URL.',
        ),
        DeclareLaunchArgument(
            'fps',
            default_value='8.0',
            description='Requested polling rate. Actual FPS depends on network and robot response time.',
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='robotiq_wrist_camera',
            description='Frame id used in Image and CameraInfo headers.',
        ),
        Node(
            package='robotiq_camera_bridge',
            executable='robotiq_camera_bridge',
            name='robotiq_camera_bridge',
            output='screen',
            parameters=[{
                'camera_url': camera_url,
                'fps': fps,
                'frame_id': frame_id,
            }],
        ),
    ])
