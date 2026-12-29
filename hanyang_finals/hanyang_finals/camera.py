"""Publish USB camera frames using OpenCV's V4L2 backend."""

import signal

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image


def main(args=None):
    stopping = False

    def interrupt(_signum, _frame):
        nonlocal stopping
        stopping = True

    # Ctrl+C / launch SIGINT only sets a flag, so a second signal cannot interrupt the cleanup below.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = None
    capture = None
    try:
        node = rclpy.create_node('track_camera')
        index = node.declare_parameter('device_id', 0).value
        width = node.declare_parameter('width', 640).value
        height = node.declare_parameter('height', 480).value
        frequency = node.declare_parameter('frequency', 20.0).value
        frame_id = node.declare_parameter('frame_id', 'camera_optical_frame').value
        if min(width, height, frequency) <= 0:
            node.get_logger().error('Camera width, height and frequency must be positive.')
            return 1

        capture = cv2.VideoCapture(index, cv2.CAP_V4L2)
        if not capture.isOpened():
            node.get_logger().error(f'Could not open /dev/video{index} with OpenCV V4L2.')
            return 1
        for prop, value in ((cv2.CAP_PROP_FRAME_WIDTH, width), (cv2.CAP_PROP_FRAME_HEIGHT, height)):
            if capture.get(prop) != value:
                capture.set(prop, value)

        bridge = CvBridge()
        publisher = None

        def publish_frame():
            nonlocal publisher
            ok, frame = capture.read()
            if not ok or frame is None:
                node.get_logger().warning(f'No frame received from /dev/video{index}.',
                                          throttle_duration_sec=2.0)
                return
            image = bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            image.header.frame_id = frame_id
            image.header.stamp = node.get_clock().now().to_msg()
            if publisher is None:
                publisher = node.create_publisher(Image, 'image', qos_profile_sensor_data)
                node.get_logger().info(f'Camera /dev/video{index} ready via V4L2 '
                                       f'({image.width}x{image.height}).')
            publisher.publish(image)

        node.create_timer(1 / frequency, publish_frame)
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    except ExternalShutdownException:
        pass
    finally:
        if capture is not None:
            capture.release()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return 0
