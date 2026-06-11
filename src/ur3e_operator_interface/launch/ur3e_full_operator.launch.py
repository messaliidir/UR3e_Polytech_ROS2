from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_ip = LaunchConfiguration('robot_ip')
    camera_url = LaunchConfiguration('camera_url')
    camera_fps = LaunchConfiguration('camera_fps')
    kinematics_params_file = LaunchConfiguration('kinematics_params_file')
    enable_direct_urscript = LaunchConfiguration('enable_direct_urscript')
    tcp_pose_source = LaunchConfiguration('tcp_pose_source')
    tcp_parent_frame = LaunchConfiguration('tcp_parent_frame')
    tcp_child_frame = LaunchConfiguration('tcp_child_frame')

    ur_control_launch = PathJoinSubstitution([
        FindPackageShare('ur_robot_driver'),
        'launch',
        'ur_control.launch.py',
    ])
    default_kinematics_params_file = PathJoinSubstitution([
        FindPackageShare('ur3e_operator_interface'),
        'config',
        'ur3e_calibration.yaml',
    ])

    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.0.5'),
        DeclareLaunchArgument(
            'kinematics_params_file',
            default_value=default_kinematics_params_file,
        ),
        DeclareLaunchArgument(
            'camera_url',
            default_value='http://192.168.0.5:4242/current.jpg?type=color',
        ),
        DeclareLaunchArgument('camera_fps', default_value='5.0'),
        DeclareLaunchArgument('enable_direct_urscript', default_value='true'),
        DeclareLaunchArgument('tcp_pose_source', default_value='topic'),
        DeclareLaunchArgument('tcp_parent_frame', default_value='base'),
        DeclareLaunchArgument('tcp_child_frame', default_value='tool0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ur_control_launch),
            launch_arguments={
                'ur_type': 'ur3e',
                'robot_ip': robot_ip,
                'kinematics_params_file': kinematics_params_file,
                'launch_rviz': 'false',
                'headless_mode': 'true',
            }.items(),
        ),
        Node(
            package='ros2_robotiqgripper',
            executable='server.py',
            name='robotiq_gripper_server',
            output='screen',
            parameters=[{'IPAddress': robot_ip}],
        ),
        Node(
            package='robotiq_camera_bridge',
            executable='robotiq_camera_bridge',
            namespace='robotiq_camera',
            name='robotiq_camera_bridge',
            output='screen',
            parameters=[{
                'camera_url': camera_url,
                'fps': camera_fps,
                'frame_id': 'robotiq_wrist_camera',
            }],
        ),
        Node(
            package='ur3e_operator_interface',
            executable='operator_interface',
            output='screen',
            parameters=[{
                'image_topic': '/robotiq_camera/image_raw',
                'enable_direct_urscript': ParameterValue(
                    enable_direct_urscript,
                    value_type=bool,
                ),
                'tcp_pose_source': tcp_pose_source,
                'tcp_parent_frame': tcp_parent_frame,
                'tcp_child_frame': tcp_child_frame,
            }],
        ),
    ])
