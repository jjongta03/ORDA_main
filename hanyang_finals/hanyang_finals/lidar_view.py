"""라이다 화면: /scan을 위에서 내려다본 그림으로 띄웁니다 (차량 정면이 위쪽, 원 간격 1 m).

lidar_front_deg: 차량 정면 방향의 라이다 각도 (이 차량은 0°가 뒤쪽이므로 180).
창에서 q 또는 Esc를 누르면 종료합니다.
"""

import math
import signal

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


WINDOW = 'LiDAR (front is up)'
SIZE, CENTER, SCALE = 480, 240, 70  # 70 px = 1 m
MAX_RANGE_M = 3.3
FRONT_HALF_DEG = 18.0  # 'Front' 거리를 잴 전방 각도 범위 (±)


class LidarView(Node):
    def __init__(self):
        super().__init__('lidar_view')
        self.front_deg = self.declare_parameter('lidar_front_deg', 180.0).value
        self.image = self.blank()
        cv2.putText(self.image, 'Waiting for /scan', (150, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (210, 210, 210), 1)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
        cv2.resizeWindow(WINDOW, SIZE, SIZE)
        self.closed = False
        self.create_timer(1 / 20, self.render)

    @staticmethod
    def blank():
        image = np.full((SIZE, SIZE, 3), 22, dtype=np.uint8)
        for radius in (1, 2, 3):
            cv2.circle(image, (CENTER, CENTER), radius * SCALE, (65, 65, 65), 1)
            cv2.putText(image, f'{radius}m', (CENTER + 4, CENTER - radius * SCALE + 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (120, 120, 120), 1)
        cv2.line(image, (CENTER, 0), (CENTER, SIZE), (45, 45, 45), 1)
        cv2.line(image, (0, CENTER), (SIZE, CENTER), (45, 45, 45), 1)
        cv2.arrowedLine(image, (CENTER, CENTER + 8), (CENTER, CENTER - 16), (0, 220, 255), 2)
        return image

    def on_scan(self, scan):
        distances = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + np.arange(distances.size) * scan.angle_increment
        # 차량 기준 방위각: 0 = 정면, + = 왼쪽
        bearings = (angles - math.radians(self.front_deg) + math.pi) % (2 * math.pi) - math.pi
        valid = np.isfinite(distances) & (distances >= scan.range_min) & (distances <= scan.range_max)

        image = self.blank()
        shown = valid & (distances <= MAX_RANGE_M)
        x = np.rint(CENTER - np.sin(bearings[shown]) * distances[shown] * SCALE).astype(int)
        y = np.rint(CENTER - np.cos(bearings[shown]) * distances[shown] * SCALE).astype(int)
        inside = (0 <= x) & (x < SIZE) & (0 <= y) & (y < SIZE)
        for px, py in zip(x[inside], y[inside]):
            cv2.circle(image, (int(px), int(py)), 2, (100, 255, 100), -1)

        front = valid & (np.abs(bearings) <= math.radians(FRONT_HALF_DEG))
        front_text = f'{distances[front].min():.2f} m' if front.any() else '-'
        cv2.putText(image, f'Front: {front_text}', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.putText(image, f'points: {int(valid.sum())}', (8, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 180, 180), 1)
        self.image = image

    def render(self):
        cv2.imshow(WINDOW, self.image)
        key = cv2.waitKey(1)
        self.closed = key in (27, ord('q')) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1


def main(args=None):
    stopping = False

    def interrupt(_signum, _frame):
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    node = LidarView()
    try:
        while not stopping and not node.closed and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()
