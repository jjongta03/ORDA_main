"""참가자 주행 노드 스켈레톤.

카메라와 라이다를 받아 30 Hz로 [steer, speed]를 /motor에 보냅니다.
주행 판단은 compute_command() 한 곳에 작성하면 됩니다.

명령 값
  steer: 45 왼쪽 끝, 90 직진, 135 오른쪽 끝
  speed: 90 정지(중립), 98~119 전진 (클수록 빠름)

센서가 끊기면(camera_timeout_s, lidar_timeout_s) 이 노드가 중립을 보내고,
명령이 0.25초 이상 끊기거나 범위를 벗어나면 모터 브리지(motor_serial)가 중립을 보냅니다.
"""

import math
import time

from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Int16MultiArray, String

from hanyang_finals.motor import MOTOR_PERIOD_S, NEUTRAL, spin_node


STEER_RANGE = (45, 135)
SPEED_RANGE = (90, 119)


class TrackDrive(Node):
    def __init__(self):
        super().__init__('track_drive')
        defaults = {
            'enable_motion': True,      # false: 판단만 하고 /motor는 보내지 않음
            'camera_timeout_s': 0.40,   # 이 시간 넘게 영상이 없으면 정지
            'lidar_timeout_s': 0.50,    # 이 시간 넘게 스캔이 없으면 정지
            'lidar_front_deg': 180.0,   # 차량 정면 방향의 라이다 각도 (이 차량은 0°가 뒤쪽)
            'drive_speed': 99,          # 예시용 기본 전진 속도
        }
        self.config = {name: self.declare_parameter(name, value).value for name, value in defaults.items()}

        self.bridge = CvBridge()
        self.image = None           # 최신 카메라 영상 (BGR, numpy)
        self.scan = None            # 최신 LaserScan 메시지
        self.camera_at = self.lidar_at = -math.inf

        self.motor_pub = None
        if self.config['enable_motion']:
            self.motor_pub = self.create_publisher(Int16MultiArray, 'motor_topic', 1)
        self.status_pub = self.create_publisher(String, '/hanyang_finals/status', 1)
        self.create_subscription(Image, 'camera_topic', self.on_image, QoSProfile(
            depth=1, reliability=qos_profile_sensor_data.reliability))
        self.create_subscription(LaserScan, 'lidar_topic', self.on_scan, qos_profile_sensor_data)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(MOTOR_PERIOD_S, self.control, clock=self.steady_clock)
        mode = '모터 명령 발행' if self.motor_pub else '미리보기 모드 (모터 명령 발행 꺼짐)'
        self.get_logger().info(f'주행 노드 시작: {mode}')

    # ------------------------------------------------------------------ 센서 입력
    def on_image(self, message):
        try:
            self.image = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.get_logger().warning(f'Camera frame skipped: {exc}', throttle_duration_sec=2.0)
            return
        self.camera_at = time.monotonic()

    def on_scan(self, message):
        self.scan = message
        self.lidar_at = time.monotonic()

    def scan_points(self, scan):
        """유효한 라이다 점을 차량 좌표(m)로: x 앞(+), y 왼쪽(+)."""
        distances = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + np.arange(distances.size) * scan.angle_increment
        bearings = angles - math.radians(self.config['lidar_front_deg'])
        valid = np.isfinite(distances) & (distances >= scan.range_min) & (distances <= scan.range_max)
        return distances[valid] * np.cos(bearings[valid]), distances[valid] * np.sin(bearings[valid])

    # ------------------------------------------------------------------ 주행 판단
    def compute_command(self, image, scan):
        """여기에 주행 알고리즘을 작성하세요.

        image: 최신 카메라 영상 (numpy, BGR, 기본 640x480)
        scan:  최신 sensor_msgs/LaserScan (self.scan_points(scan)으로 x, y 배열을 얻을 수 있음)
        반환:  (steer, speed, state)  state는 상태 토픽에 표시할 짧은 문자열

        예) 차선 검출 → 조향 오차 → PID, 라이다로 전방 장애물 확인, 신호등 인식 등
        """
        # TODO: 차선 인식과 제어를 구현하세요. 지금은 정지 상태를 유지합니다.
        return NEUTRAL[0], NEUTRAL[1], 'todo'

    # ------------------------------------------------------------------ 30 Hz 제어 루프
    def control(self):
        now = time.monotonic()
        steer, speed = NEUTRAL
        if now - self.camera_at > self.config['camera_timeout_s']:
            state = 'waiting_camera'
        elif now - self.lidar_at > self.config['lidar_timeout_s']:
            state = 'waiting_lidar'
        else:
            try:
                steer, speed, state = self.compute_command(self.image, self.scan)
                steer = int(np.clip(round(steer), *STEER_RANGE))
                speed = int(np.clip(round(speed), *SPEED_RANGE))
            except Exception as exc:  # 알고리즘 오류가 나도 차량은 멈추도록
                self.get_logger().error(f'compute_command failed: {exc!r}', throttle_duration_sec=1.0)
                steer, speed, state = *NEUTRAL, 'error'
        if self.motor_pub:
            self.motor_pub.publish(Int16MultiArray(data=[steer, speed]))
        prefix = '' if self.motor_pub else 'preview '
        self.status_pub.publish(String(data=f'{prefix}{state} | steer={steer} speed={speed}'))

    def stop(self):
        if self.motor_pub:
            self.motor_pub.publish(Int16MultiArray(data=list(NEUTRAL)))


def main(args=None):
    spin_node(TrackDrive, args)
