import math
import threading
import tkinter as tk
from tkinter import ttk

import cv2
import rclpy
from control_msgs.action import FollowJointTrajectory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from PIL import Image as PilImage
from PIL import ImageTk
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from ros2_robotiqgripper.srv import RobotiqGripper
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint


JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
]

PRESETS = {
    'Home view': [0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
    'Ready front': [0.0, -1.57, 0.0, -1.57, 0.0, 0.0],
}

TCP_FIELDS = ['x', 'y', 'z', 'rx', 'ry', 'rz']
MAX_JOINT_ACCEL = 6.0
MAX_JOINT_SPEED = 3.14
MAX_LINEAR_ACCEL = 3.0
MAX_LINEAR_SPEED = 1.0


def quaternion_to_rpy(quaternion):
    x = quaternion.x
    y = quaternion.y
    z = quaternion.z
    w = quaternion.w

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


def parameter_to_bool(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.lower() in ('1', 'true', 'yes', 'on')
    return bool(value)


class CameraViewNode(Node):
    def __init__(self):
        super().__init__('ur3e_camera_viewer')

        self.declare_parameter('image_topic', '/robotiq_camera/image_raw')
        image_topic = self.get_parameter('image_topic').value

        self.bridge = CvBridge()
        self.latest_frame = None
        self.frame_lock = threading.Lock()

        self.create_subscription(Image, image_topic, self.image_callback, 10)
        self.get_logger().info(f'Camera topic: {image_topic}')

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warn(f'Could not convert image: {exc}')
            return

        with self.frame_lock:
            self.latest_frame = frame

    def get_latest_frame(self):
        with self.frame_lock:
            if self.latest_frame is None:
                return None
            return self.latest_frame.copy()


class RobotMotionNode(Node):
    def __init__(self):
        super().__init__('ur3e_motion_controller')

        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('tcp_pose_source', 'topic')
        self.declare_parameter('tcp_pose_topic', '/tcp_pose_broadcaster/pose')
        self.declare_parameter('tcp_parent_frame', 'base')
        self.declare_parameter('tcp_child_frame', 'tool0')
        self.declare_parameter('gripper_service', '/Robotiq_Gripper')
        self.declare_parameter('enable_direct_urscript', True)
        self.declare_parameter('script_command_topic', '/urscript_interface/script_command')
        self.declare_parameter('dashboard_play_service', '/dashboard_client/play')
        self.declare_parameter(
            'resend_robot_program_service',
            '/io_and_status_controller/resend_robot_program',
        )
        self.declare_parameter(
            'trajectory_action',
            '/scaled_joint_trajectory_controller/follow_joint_trajectory',
        )

        joint_states_topic = self.get_parameter('joint_states_topic').value
        tcp_pose_source = self.get_parameter('tcp_pose_source').value
        tcp_pose_topic = self.get_parameter('tcp_pose_topic').value
        tcp_parent_frame = self.get_parameter('tcp_parent_frame').value
        tcp_child_frame = self.get_parameter('tcp_child_frame').value
        gripper_service = self.get_parameter('gripper_service').value
        self.direct_urscript_enabled = parameter_to_bool(self.get_parameter('enable_direct_urscript').value)
        script_command_topic = self.get_parameter('script_command_topic').value
        dashboard_play_service = self.get_parameter('dashboard_play_service').value
        resend_robot_program_service = self.get_parameter('resend_robot_program_service').value
        trajectory_action = self.get_parameter('trajectory_action').value

        self.latest_joints = {name: 0.0 for name in JOINT_NAMES}
        self.received_joint_state = False
        self.latest_tcp_pose = None
        self.joint_lock = threading.Lock()
        self.tcp_pose_lock = threading.Lock()
        self.status_callback = None
        self.current_goal_handle = None
        self.goal_lock = threading.Lock()
        self.tf_buffer = None
        self.tf_listener = None

        self.create_subscription(JointState, joint_states_topic, self.joint_state_callback, 10)
        if tcp_pose_source == 'tf':
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_timer(0.1, lambda: self.update_tcp_pose_from_tf(tcp_parent_frame, tcp_child_frame))
        else:
            self.create_subscription(PoseStamped, tcp_pose_topic, self.tcp_pose_callback, 10)

        self.script_publisher = self.create_publisher(String, script_command_topic, 10)

        self.gripper_client = self.create_client(RobotiqGripper, gripper_service)
        self.dashboard_play_client = self.create_client(Trigger, dashboard_play_service)
        self.resend_robot_program_client = self.create_client(Trigger, resend_robot_program_service)
        self.trajectory_client = ActionClient(self, FollowJointTrajectory, trajectory_action)

        self.get_logger().info(f'Joint states topic: {joint_states_topic}')
        if tcp_pose_source == 'tf':
            self.get_logger().info(f'TCP pose source: TF {tcp_parent_frame} -> {tcp_child_frame}')
        else:
            self.get_logger().info(f'TCP pose topic: {tcp_pose_topic}')
        self.get_logger().info(f'Gripper service: {gripper_service}')
        self.get_logger().info(f'URScript command topic: {script_command_topic}')
        if not self.direct_urscript_enabled:
            self.get_logger().warn('Direct URScript commands disabled by parameter')
        self.get_logger().info(f'Dashboard play service: {dashboard_play_service}')
        self.get_logger().info(f'Resend robot program service: {resend_robot_program_service}')
        self.get_logger().info(f'Trajectory action: {trajectory_action}')

    def joint_state_callback(self, msg):
        with self.joint_lock:
            for name, position in zip(msg.name, msg.position):
                if name in self.latest_joints:
                    self.latest_joints[name] = position
                    self.received_joint_state = True

    def tcp_pose_callback(self, msg):
        pose = msg.pose
        roll, pitch, yaw = quaternion_to_rpy(pose.orientation)
        with self.tcp_pose_lock:
            self.latest_tcp_pose = {
                'x': pose.position.x,
                'y': pose.position.y,
                'z': pose.position.z,
                'rx': roll,
                'ry': pitch,
                'rz': yaw,
            }

    def update_tcp_pose_from_tf(self, parent_frame, child_frame):
        try:
            transform = self.tf_buffer.lookup_transform(parent_frame, child_frame, Time())
        except TransformException:
            return

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        roll, pitch, yaw = quaternion_to_rpy(rotation)
        with self.tcp_pose_lock:
            self.latest_tcp_pose = {
                'x': translation.x,
                'y': translation.y,
                'z': translation.z,
                'rx': roll,
                'ry': pitch,
                'rz': yaw,
            }

    def get_latest_joints(self):
        with self.joint_lock:
            if not self.received_joint_state:
                return None
            return dict(self.latest_joints)

    def get_latest_tcp_pose(self):
        with self.tcp_pose_lock:
            if self.latest_tcp_pose is None:
                return None
            return dict(self.latest_tcp_pose)

    def send_gripper(self, action):
        if not self.gripper_client.wait_for_service(timeout_sec=0.2):
            self._set_status('Gripper service is not available')
            return

        request = RobotiqGripper.Request()
        request.action = action
        future = self.gripper_client.call_async(request)
        future.add_done_callback(lambda result: self._handle_gripper_response(action, result))
        self._set_status(f'Sent gripper command: {action}')

    def _handle_gripper_response(self, action, future):
        try:
            response = future.result()
        except Exception as exc:
            self._set_status(f'Gripper {action} failed: {exc}')
            return

        if response.success:
            self._set_status(f'Gripper {action}: {response.average:.1f}% closed')
        else:
            self._set_status(f'Gripper {action} rejected: {response.message}')

    def send_joint_goal(self, positions, duration_sec):
        if not self.trajectory_client.wait_for_server(timeout_sec=0.5):
            self._set_status('Trajectory action server is not available')
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = int(duration_sec)
        point.time_from_start.nanosec = int((duration_sec - int(duration_sec)) * 1e9)
        goal.trajectory.points.append(point)

        future = self.trajectory_client.send_goal_async(goal)
        future.add_done_callback(self._handle_goal_response)
        self._set_status('Sent joint trajectory goal')

    def stop_motion(self):
        with self.goal_lock:
            goal_handle = self.current_goal_handle

        if goal_handle is not None:
            goal_handle.cancel_goal_async()

        if self.direct_urscript_enabled:
            self._publish_script('stopj(2.0)', 'Stop motion command sent')
        elif goal_handle is not None:
            self._set_status('Trajectory cancel requested')
        else:
            self._set_status('No active trajectory goal to cancel')

    def send_movej(self, positions, acceleration, velocity):
        if not self.direct_urscript_enabled:
            self._set_status('Direct URScript is disabled; use Send Joint Goal')
            return

        positions_text = self._format_values(positions)
        script = f'movej([{positions_text}], a={acceleration:.4f}, v={velocity:.4f})'
        self._publish_script(script, 'Sent movej velocity command')

    def send_movel(self, pose, acceleration, velocity):
        if not self.direct_urscript_enabled:
            self._set_status('Direct URScript is disabled; Cartesian MoveL is unavailable')
            return

        pose_text = self._format_values(pose)
        script = f'movel(p[{pose_text}], a={acceleration:.4f}, v={velocity:.4f})'
        self._publish_script(script, 'Sent movel TCP command')

    def resume_robot_program(self):
        if not self.resend_robot_program_client.wait_for_service(timeout_sec=0.2):
            self._set_status('Resend robot program service is not available')
            return

        future = self.resend_robot_program_client.call_async(Trigger.Request())
        future.add_done_callback(self._handle_resend_response)
        self._set_status('Requested robot program resend')

    def _handle_resend_response(self, future):
        try:
            response = future.result()
        except Exception as exc:
            self._set_status(f'Resend robot program failed: {exc}')
            return

        if not response.success:
            self._set_status(f'Resend robot program rejected: {response.message}')
            return

        if not self.dashboard_play_client.wait_for_service(timeout_sec=0.2):
            self._set_status('Dashboard play service is not available')
            return

        play_future = self.dashboard_play_client.call_async(Trigger.Request())
        play_future.add_done_callback(self._handle_play_response)
        self._set_status('Requested dashboard play')

    def _handle_play_response(self, future):
        try:
            response = future.result()
        except Exception as exc:
            self._set_status(f'Dashboard play failed: {exc}')
            return

        if response.success:
            self._set_status('Robot program relaunched')
        else:
            self._set_status(f'Dashboard play rejected: {response.message}')

    def _publish_script(self, script, status):
        if self.script_publisher is None:
            self._set_status('Direct URScript publisher is not active')
            return

        msg = String()
        msg.data = script
        self.script_publisher.publish(msg)
        self._set_status(status)

    def _format_values(self, values):
        return ','.join(f'{value:.5f}' for value in values)

    def _handle_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._set_status('Trajectory goal rejected')
            return

        with self.goal_lock:
            self.current_goal_handle = goal_handle

        self._set_status('Trajectory goal accepted')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._handle_goal_result)

    def _handle_goal_result(self, future):
        result = future.result().result
        with self.goal_lock:
            self.current_goal_handle = None
        self._set_status(f'Trajectory finished with error_code={result.error_code}')

    def _set_status(self, message):
        self.get_logger().info(message)
        if self.status_callback:
            self.status_callback(message)


class OperatorInterface:
    def __init__(self, motion_node, camera_node):
        self.node = motion_node
        self.camera_node = camera_node
        self.node.status_callback = self.set_status_threadsafe

        self.root = tk.Tk()
        self.root.title('UR3e Robotiq Operator Interface')
        self.root.geometry('1240x760')
        self.root.minsize(980, 620)
        self.root.protocol('WM_DELETE_WINDOW', self.close)

        self.photo = None
        self.status_var = tk.StringVar(value='Ready')
        self.duration_var = tk.DoubleVar(value=5.0)
        self.repeat_presets_active = False
        self.repeat_next_index = 0
        self.repeat_button_var = tk.StringVar(value='Start Repeat Home/Ready')
        self.max_speed_var = tk.BooleanVar(value=False)
        self.manual_live_var = tk.BooleanVar(value=False)
        self.manual_live_job = None
        self.updating_joint_controls = False
        self.joint_speed_var = tk.DoubleVar(value=0.4)
        self.joint_accel_var = tk.DoubleVar(value=0.8)
        self.linear_speed_var = tk.DoubleVar(value=0.08)
        self.linear_accel_var = tk.DoubleVar(value=0.4)
        self.track_tcp_var = tk.BooleanVar(value=False)
        self.joint_vars = [tk.DoubleVar(value=0.0) for _ in JOINT_NAMES]
        self.tcp_pose_vars = {
            name: tk.StringVar(value='--')
            for name in TCP_FIELDS
        }
        self.cartesian_vars = {
            'x': tk.DoubleVar(value=0.250),
            'y': tk.DoubleVar(value=-0.250),
            'z': tk.DoubleVar(value=0.250),
            'rx': tk.DoubleVar(value=3.140),
            'ry': tk.DoubleVar(value=0.000),
            'rz': tk.DoubleVar(value=0.000),
        }

        self._build_style()
        self._build_layout()
        self._schedule_camera_update()
        self._schedule_tcp_pose_update()

    def _build_style(self):
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('TFrame', background='#f5f7fb')
        style.configure('Panel.TFrame', background='#ffffff', relief='flat')
        style.configure('TLabel', background='#f5f7fb', foreground='#17202a')
        style.configure('Panel.TLabel', background='#ffffff', foreground='#17202a')
        style.configure('Title.TLabel', font=('Arial', 20, 'bold'), background='#ffffff')
        style.configure('Section.TLabel', font=('Arial', 12, 'bold'), background='#ffffff')
        style.configure('Status.TLabel', background='#101820', foreground='#dce6f0')
        style.configure('TButton', padding=(12, 8), font=('Arial', 10, 'bold'))
        style.configure('Primary.TButton', background='#0f5f8f', foreground='#ffffff')
        style.map('Primary.TButton', background=[('active', '#0a3d5c')])
        style.configure('Danger.TButton', background='#8f1f1f', foreground='#ffffff')
        style.map('Danger.TButton', background=[('active', '#6f1717')])

    def _build_layout(self):
        main = ttk.Frame(self.root, padding=16)
        main.pack(fill=tk.BOTH, expand=True)
        main.columnconfigure(0, weight=0, minsize=390)
        main.columnconfigure(1, weight=1)
        main.rowconfigure(0, weight=1)

        controls = ttk.Frame(main, style='Panel.TFrame', padding=18)
        controls.grid(row=0, column=0, sticky='nsew', padx=(0, 14))
        controls.columnconfigure(0, weight=1)

        camera = ttk.Frame(main, style='Panel.TFrame', padding=18)
        camera.grid(row=0, column=1, sticky='nsew')
        camera.columnconfigure(0, weight=1)
        camera.rowconfigure(1, weight=3)
        camera.rowconfigure(3, weight=1)

        ttk.Label(controls, text='Robot Controls', style='Title.TLabel').grid(
            row=0, column=0, sticky='w', pady=(0, 14)
        )

        self._build_gripper_controls(controls, row=1)
        self._build_joint_controls(controls, row=2)
        self._build_cartesian_controls(controls, row=3)
        self._build_status(controls, row=4)

        ttk.Label(camera, text='Robotiq Wrist Camera', style='Title.TLabel').grid(
            row=0, column=0, sticky='w', pady=(0, 12)
        )

        self.camera_label = tk.Label(
            camera,
            text='Waiting for /robotiq_camera/image_raw',
            bg='#101820',
            fg='#dce6f0',
            font=('Arial', 16, 'bold'),
        )
        self.camera_label.grid(row=1, column=0, sticky='nsew')

        self._build_motion_controls(camera, row=2)
        self._build_tcp_pose_view(camera, row=3)

    def _build_gripper_controls(self, parent, row):
        frame = ttk.LabelFrame(parent, text='Gripper', padding=12)
        frame.grid(row=row, column=0, sticky='ew', pady=(0, 16))
        frame.columnconfigure((0, 1), weight=1)

        ttk.Button(
            frame,
            text='Open',
            style='Primary.TButton',
            command=lambda: self.node.send_gripper('OPEN'),
        ).grid(row=0, column=0, sticky='ew', padx=(0, 8))

        ttk.Button(
            frame,
            text='Close',
            style='Danger.TButton',
            command=lambda: self.node.send_gripper('CLOSE'),
        ).grid(row=0, column=1, sticky='ew')

    def _build_motion_controls(self, parent, row):
        frame = ttk.LabelFrame(parent, text='Motion safety', padding=12)
        frame.grid(row=row, column=0, sticky='ew', pady=(12, 0))
        frame.columnconfigure((0, 1), weight=1)

        ttk.Button(
            frame,
            text='Stop Motion',
            style='Danger.TButton',
            command=self.stop_motion,
        ).grid(row=0, column=0, sticky='ew', padx=(0, 8))

        ttk.Button(
            frame,
            text='Relaunch',
            style='Primary.TButton',
            command=self.resume_robot_program,
        ).grid(row=0, column=1, sticky='ew')

    def _build_joint_controls(self, parent, row):
        frame = ttk.LabelFrame(parent, text='Joint trajectory', padding=12)
        frame.grid(row=row, column=0, sticky='nsew', pady=(0, 16))
        frame.columnconfigure(1, weight=1)

        for index, joint_name in enumerate(JOINT_NAMES):
            ttk.Label(frame, text=joint_name).grid(row=index, column=0, sticky='w', pady=5)
            scale = ttk.Scale(
                frame,
                from_=-math.pi,
                to=math.pi,
                variable=self.joint_vars[index],
                command=lambda value, i=index: self._on_joint_control_changed(i),
            )
            scale.grid(row=index, column=1, sticky='ew', padx=10)
            spinbox = ttk.Spinbox(
                frame,
                from_=-math.pi,
                to=math.pi,
                increment=0.01,
                textvariable=self.joint_vars[index],
                width=9,
                command=lambda i=index: self._on_joint_control_changed(i),
            )
            spinbox.grid(
                row=index, column=2, sticky='e'
            )
            spinbox.bind('<Return>', lambda event, i=index: self._on_joint_control_changed(i))
            spinbox.bind('<FocusOut>', lambda event, i=index: self._on_joint_control_changed(i))

        ttk.Label(frame, text='Duration (s)').grid(row=6, column=0, sticky='w', pady=(14, 5))
        ttk.Spinbox(
            frame,
            from_=1.0,
            to=20.0,
            increment=0.5,
            textvariable=self.duration_var,
            width=8,
        ).grid(row=6, column=1, sticky='w', pady=(14, 5))

        ttk.Checkbutton(
            frame,
            text='Max speed',
            variable=self.max_speed_var,
        ).grid(row=6, column=2, sticky='e', pady=(14, 5))

        ttk.Checkbutton(
            frame,
            text='Manual live',
            variable=self.manual_live_var,
            command=self._on_manual_live_toggled,
        ).grid(row=7, column=0, sticky='w', pady=(12, 0))

        preset_frame = ttk.Frame(frame)
        preset_frame.grid(row=8, column=0, columnspan=3, sticky='ew', pady=(12, 0))
        preset_frame.columnconfigure((0, 1, 2), weight=1)

        for idx, preset_name in enumerate(PRESETS):
            ttk.Button(
                preset_frame,
                text=preset_name,
                command=lambda name=preset_name: self.apply_preset(name),
            ).grid(row=0, column=idx, sticky='ew', padx=(0 if idx == 0 else 6, 0))

        ttk.Button(
            preset_frame,
            text='Current robot',
            command=self.use_current_joints,
        ).grid(row=0, column=2, sticky='ew', padx=(6, 0))

        ttk.Button(
            frame,
            text='Send Joint Goal',
            style='Primary.TButton',
            command=self.send_joint_goal,
        ).grid(row=9, column=0, columnspan=3, sticky='ew', pady=(14, 0))

        ttk.Button(
            frame,
            textvariable=self.repeat_button_var,
            command=self.toggle_repeat_presets,
        ).grid(row=10, column=0, columnspan=3, sticky='ew', pady=(10, 0))

        speed_frame = ttk.Frame(frame)
        speed_frame.grid(row=11, column=0, columnspan=3, sticky='ew', pady=(14, 0))
        speed_frame.columnconfigure((1, 3), weight=1)

        ttk.Label(speed_frame, text='v rad/s').grid(row=0, column=0, sticky='w')
        ttk.Spinbox(
            speed_frame,
            from_=0.01,
            to=3.14,
            increment=0.05,
            textvariable=self.joint_speed_var,
            width=8,
        ).grid(row=0, column=1, sticky='ew', padx=(6, 12))

        ttk.Label(speed_frame, text='a rad/s2').grid(row=0, column=2, sticky='w')
        ttk.Spinbox(
            speed_frame,
            from_=0.05,
            to=6.0,
            increment=0.05,
            textvariable=self.joint_accel_var,
            width=8,
        ).grid(row=0, column=3, sticky='ew', padx=(6, 0))

        ttk.Button(
            frame,
            text='Send MoveJ Speed',
            style='Primary.TButton',
            command=self.send_movej,
        ).grid(row=12, column=0, columnspan=3, sticky='ew', pady=(10, 0))

    def _build_cartesian_controls(self, parent, row):
        frame = ttk.LabelFrame(parent, text='TCP linear move', padding=12)
        frame.grid(row=row, column=0, sticky='ew', pady=(0, 16))
        frame.columnconfigure((1, 3), weight=1)

        for index, name in enumerate(TCP_FIELDS):
            row_index = index // 2
            col_index = (index % 2) * 2
            ttk.Label(frame, text=name).grid(row=row_index, column=col_index, sticky='w', pady=4)
            ttk.Spinbox(
                frame,
                from_=-6.28,
                to=6.28,
                increment=0.01,
                textvariable=self.cartesian_vars[name],
                width=8,
            ).grid(row=row_index, column=col_index + 1, sticky='ew', padx=(6, 12), pady=4)

        ttk.Label(frame, text='v m/s').grid(row=3, column=0, sticky='w', pady=(10, 4))
        ttk.Spinbox(
            frame,
            from_=0.005,
            to=1.0,
            increment=0.01,
            textvariable=self.linear_speed_var,
            width=8,
        ).grid(row=3, column=1, sticky='ew', padx=(6, 12), pady=(10, 4))

        ttk.Label(frame, text='a m/s2').grid(row=3, column=2, sticky='w', pady=(10, 4))
        ttk.Spinbox(
            frame,
            from_=0.05,
            to=3.0,
            increment=0.05,
            textvariable=self.linear_accel_var,
            width=8,
        ).grid(row=3, column=3, sticky='ew', padx=(6, 12), pady=(10, 4))

        ttk.Button(
            frame,
            text='Use Current TCP',
            command=self.use_current_tcp,
        ).grid(row=4, column=0, columnspan=2, sticky='ew', pady=(10, 0), padx=(0, 6))

        ttk.Checkbutton(
            frame,
            text='Track TCP',
            variable=self.track_tcp_var,
        ).grid(row=5, column=0, columnspan=2, sticky='w', pady=(10, 0))

        ttk.Button(
            frame,
            text='Send MoveL Speed',
            style='Primary.TButton',
            command=self.send_movel,
        ).grid(row=4, column=2, columnspan=2, sticky='ew', pady=(10, 0))

    def _build_tcp_pose_view(self, parent, row):
        frame = ttk.LabelFrame(parent, text='TCP pose in base', padding=12)
        frame.grid(row=row, column=0, sticky='ew', pady=(12, 0))
        frame.columnconfigure((1, 3, 5), weight=1)

        for index, name in enumerate(TCP_FIELDS):
            row_index = index // 3
            col_index = (index % 3) * 2
            ttk.Label(frame, text=name).grid(row=row_index, column=col_index, sticky='w', padx=(0, 6))
            ttk.Label(
                frame,
                textvariable=self.tcp_pose_vars[name],
                style='Panel.TLabel',
            ).grid(row=row_index, column=col_index + 1, sticky='w', padx=(0, 18))

    def _build_status(self, parent, row):
        frame = ttk.Frame(parent, style='Panel.TFrame')
        frame.grid(row=row, column=0, sticky='ew')
        frame.columnconfigure(0, weight=1)
        ttk.Label(frame, text='Status', style='Section.TLabel').grid(row=0, column=0, sticky='w')
        ttk.Label(
            frame,
            textvariable=self.status_var,
            style='Status.TLabel',
            padding=12,
            wraplength=330,
        ).grid(row=1, column=0, sticky='ew', pady=(8, 0))

    def _on_joint_control_changed(self, index):
        try:
            value = self.joint_vars[index].get()
        except tk.TclError:
            return

        value = min(math.pi, max(-math.pi, value))
        if self.joint_vars[index].get() != value:
            self.joint_vars[index].set(value)

        if self.updating_joint_controls:
            return

        self._schedule_manual_live_command()

    def _on_manual_live_toggled(self):
        if self.manual_live_var.get():
            self.stop_repeat_presets()
            self.status_var.set('Manual live enabled')
        else:
            self.status_var.set('Manual live disabled')

    def _schedule_manual_live_command(self):
        if not self.manual_live_var.get():
            return

        self.stop_repeat_presets()
        if self.manual_live_job is not None:
            self.root.after_cancel(self.manual_live_job)
        self.manual_live_job = self.root.after(180, self._send_manual_live_command)

    def _send_manual_live_command(self):
        self.manual_live_job = None
        if not self.manual_live_var.get():
            return

        positions = [var.get() for var in self.joint_vars]
        acceleration, velocity = self._joint_motion_params()
        self.node.send_movej(positions, acceleration, velocity)
        self.status_var.set('Manual live joint command sent')

    def apply_preset(self, name):
        self.updating_joint_controls = True
        for index, value in enumerate(PRESETS[name]):
            self.joint_vars[index].set(value)
        self.updating_joint_controls = False
        self._schedule_manual_live_command()
        self.status_var.set(f'Preset loaded: {name}')

    def use_current_joints(self):
        joints = self.node.get_latest_joints()
        if joints is None:
            self.status_var.set('Joint state is not available yet')
            return

        self.updating_joint_controls = True
        for index, joint_name in enumerate(JOINT_NAMES):
            value = joints[joint_name]
            self.joint_vars[index].set(value)
        self.updating_joint_controls = False
        self.status_var.set('Current robot joints copied')

    def send_joint_goal(self):
        self.stop_repeat_presets()
        positions = [var.get() for var in self.joint_vars]
        if self.max_speed_var.get():
            acceleration, velocity = self._joint_motion_params()
            self.node.send_movej(positions, acceleration, velocity)
            return

        duration = max(1.0, self.duration_var.get())
        self.node.send_joint_goal(positions, duration)

    def stop_motion(self):
        self.stop_repeat_presets()
        self.stop_manual_live()
        self.node.stop_motion()

    def resume_robot_program(self):
        self.node.resume_robot_program()

    def stop_manual_live(self):
        if self.manual_live_job is not None:
            self.root.after_cancel(self.manual_live_job)
            self.manual_live_job = None
        if self.manual_live_var.get():
            self.manual_live_var.set(False)
            self.status_var.set('Manual live disabled')

    def send_movej(self):
        self.stop_repeat_presets()
        positions = [var.get() for var in self.joint_vars]
        acceleration, velocity = self._joint_motion_params()
        self.node.send_movej(positions, acceleration, velocity)

    def send_movel(self):
        self.stop_repeat_presets()
        pose = [self.cartesian_vars[name].get() for name in TCP_FIELDS]
        acceleration, velocity = self._linear_motion_params()
        self.node.send_movel(pose, acceleration, velocity)

    def _joint_motion_params(self):
        if self.max_speed_var.get():
            return MAX_JOINT_ACCEL, MAX_JOINT_SPEED
        return max(0.05, self.joint_accel_var.get()), max(0.01, self.joint_speed_var.get())

    def _linear_motion_params(self):
        if self.max_speed_var.get():
            return MAX_LINEAR_ACCEL, MAX_LINEAR_SPEED
        return max(0.05, self.linear_accel_var.get()), max(0.005, self.linear_speed_var.get())

    def toggle_repeat_presets(self):
        if self.repeat_presets_active:
            self.stop_repeat_presets()
            return

        self.repeat_presets_active = True
        self.repeat_next_index = 0
        self.repeat_button_var.set('Stop Repeat Home/Ready')
        self.status_var.set('Repeat Home/Ready started')
        self._send_next_repeat_preset()

    def stop_repeat_presets(self):
        if self.repeat_presets_active:
            self.repeat_presets_active = False
            self.repeat_button_var.set('Start Repeat Home/Ready')
            self.status_var.set('Repeat Home/Ready stopped')

    def _send_next_repeat_preset(self):
        if not self.repeat_presets_active:
            return

        preset_names = ['Home view', 'Ready front']
        preset_name = preset_names[self.repeat_next_index]
        positions = PRESETS[preset_name]
        previous_positions = [var.get() for var in self.joint_vars]
        self.updating_joint_controls = True
        for index, value in enumerate(positions):
            self.joint_vars[index].set(value)
        self.updating_joint_controls = False

        if self.max_speed_var.get():
            acceleration, velocity = self._joint_motion_params()
            self.node.send_movej(positions, acceleration, velocity)
            max_delta = max(
                abs(target - previous)
                for target, previous in zip(positions, previous_positions)
            )
            duration = max(0.5, max_delta / velocity + 0.5)
        else:
            duration = max(1.0, self.duration_var.get())
            self.node.send_joint_goal(positions, duration)
        self.status_var.set(f'Repeat sent: {preset_name}')

        self.repeat_next_index = (self.repeat_next_index + 1) % len(preset_names)
        wait_ms = int((duration + 0.5) * 1000)
        self.root.after(wait_ms, self._send_next_repeat_preset)

    def use_current_tcp(self):
        pose = self.node.get_latest_tcp_pose()
        if pose is None:
            self.status_var.set('TCP pose is not available yet')
            return

        for name in TCP_FIELDS:
            self.cartesian_vars[name].set(pose[name])
        self.status_var.set('Current TCP pose copied')

    def _schedule_camera_update(self):
        frame = self.camera_node.get_latest_frame()
        if frame is not None:
            self._draw_frame(frame)
        self.root.after(60, self._schedule_camera_update)

    def _schedule_tcp_pose_update(self):
        pose = self.node.get_latest_tcp_pose()
        if pose is not None:
            for name in TCP_FIELDS:
                self.tcp_pose_vars[name].set(f'{pose[name]:.4f}')
                if self.track_tcp_var.get():
                    self.cartesian_vars[name].set(pose[name])
        self.root.after(100, self._schedule_tcp_pose_update)

    def _draw_frame(self, frame):
        width = max(320, self.camera_label.winfo_width())
        height = max(240, self.camera_label.winfo_height())
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image = PilImage.fromarray(rgb)
        image.thumbnail((width, height), PilImage.LANCZOS)
        self.photo = ImageTk.PhotoImage(image=image)
        self.camera_label.configure(image=self.photo, text='')

    def set_status_threadsafe(self, message):
        self.root.after(0, lambda: self.status_var.set(message))

    def close(self):
        self.root.quit()

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    motion_node = RobotMotionNode()
    camera_node = CameraViewNode()
    executor = MultiThreadedExecutor()
    executor.add_node(motion_node)
    executor.add_node(camera_node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    app = OperatorInterface(motion_node, camera_node)
    try:
        app.run()
    finally:
        executor.shutdown()
        camera_node.destroy_node()
        motion_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
