import time

import cv2
import numpy as np
import rclpy
import requests
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class RobotiqCameraBridge(Node):
    """Publish Robotiq Wrist Camera current.jpg frames as ROS 2 images."""

    def __init__(self):
        super().__init__('robotiq_camera_bridge')

        self.declare_parameter('camera_url', 'http://192.168.0.5:4242/current.jpg?type=color')
        self.declare_parameter('frame_id', 'robotiq_wrist_camera')
        self.declare_parameter('image_topic', 'image_raw')
        self.declare_parameter('camera_info_topic', 'camera_info')
        self.declare_parameter('publish_camera_info', True)
        self.declare_parameter('fps', 8.0)
        self.declare_parameter('request_timeout', 2.0)
        self.declare_parameter('log_every_n_failures', 10)

        self.camera_url = self.get_parameter('camera_url').value
        self.frame_id = self.get_parameter('frame_id').value
        image_topic = self.get_parameter('image_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        self.publish_camera_info = bool(self.get_parameter('publish_camera_info').value)
        self.request_timeout = float(self.get_parameter('request_timeout').value)
        self.log_every_n_failures = int(self.get_parameter('log_every_n_failures').value)

        fps = float(self.get_parameter('fps').value)
        if fps <= 0.0:
            raise ValueError('fps must be greater than 0')

        self.bridge = CvBridge()
        self.session = requests.Session()
        self.failure_count = 0
        self.last_camera_info_size = None

        self.image_pub = self.create_publisher(Image, image_topic, 10)
        self.camera_info_pub = self.create_publisher(CameraInfo, camera_info_topic, 10)
        self.timer = self.create_timer(1.0 / fps, self.publish_frame)

        self.get_logger().info(f'Publishing Robotiq camera frames from {self.camera_url}')
        self.get_logger().info(f'Image topic: {self.resolve_topic_name(image_topic)}')
        if self.publish_camera_info:
            self.get_logger().info(f'CameraInfo topic: {self.resolve_topic_name(camera_info_topic)}')

    def publish_frame(self):
        if not rclpy.ok():
            return

        try:
            response = self.session.get(self.camera_url, timeout=self.request_timeout)
            response.raise_for_status()
        except requests.RequestException as exc:
            self._log_failure(f'Failed to fetch camera image: {exc}')
            return

        encoded = np.frombuffer(response.content, dtype=np.uint8)
        frame = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
        if frame is None:
            self._log_failure('Failed to decode JPEG camera image')
            return

        stamp = self.get_clock().now().to_msg()
        image_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        image_msg.header.stamp = stamp
        image_msg.header.frame_id = self.frame_id
        self.image_pub.publish(image_msg)

        if self.publish_camera_info:
            camera_info_msg = self._make_camera_info(frame, stamp)
            self.camera_info_pub.publish(camera_info_msg)

        if self.failure_count:
            self.get_logger().info('Camera stream recovered')
            self.failure_count = 0

    def _make_camera_info(self, frame, stamp):
        height, width = frame.shape[:2]
        camera_info = CameraInfo()
        camera_info.header.stamp = stamp
        camera_info.header.frame_id = self.frame_id
        camera_info.height = height
        camera_info.width = width
        camera_info.distortion_model = 'plumb_bob'
        camera_info.d = []
        camera_info.k = [0.0] * 9
        camera_info.r = [0.0] * 9
        camera_info.p = [0.0] * 12

        size = (width, height)
        if self.last_camera_info_size != size:
            self.get_logger().warn(
                'Publishing CameraInfo without calibration parameters. '
                'Use a calibrated camera_info file for accurate measurements.'
            )
            self.last_camera_info_size = size

        return camera_info

    def _log_failure(self, message):
        self.failure_count += 1
        if self.failure_count == 1 or self.failure_count % self.log_every_n_failures == 0:
            self.get_logger().warn(f'{message} (failure #{self.failure_count})')
        time.sleep(0.01)


def main(args=None):
    rclpy.init(args=args)
    node = RobotiqCameraBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
