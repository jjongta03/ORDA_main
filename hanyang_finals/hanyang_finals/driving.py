"""참가자 주행 노드.

카메라와 라이다를 받아 30 Hz로 [steer, speed]를 /motor에 보냅니다.
차선 인식은 lane.py, 빨간불 정지는 signal_stop.py, 라바콘 길은 cone_road.py, 주행 판단은 compute_command()에 있습니다.

명령 값
  steer: 45 왼쪽 끝, 90 직진, 135 오른쪽 끝
  speed: 90 정지(중립), 98~119 전진 (클수록 빠름)

센서가 끊기면(camera_timeout_s, lidar_timeout_s) 이 노드가 중립을 보내고,
명령이 0.25초 이상 끊기거나 범위를 벗어나면 모터 브리지(motor_serial)가 중립을 보냅니다.
"""

from collections import deque
import math
import time

from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Int16MultiArray, String

from hanyang_finals.cone_road import ConeRoad, find_cones
from hanyang_finals.lane import LaneTracker, cone_beside_lane, object_beside_lane, pursuit_angle, straight_lane
from hanyang_finals.motor import MAX_STEER_STEP, MOTOR_PERIOD_S, NEUTRAL, spin_node
from hanyang_finals.signal_stop import RedStop


STEER_RANGE = (45, 135)
SPEED_RANGE = (90, 119)
LAP_MIN_S = 10.0            # 출발하고 이 시간이 지나 체커보드를 보면 한 바퀴를 돈 것
START_FRAMES = 5            # 출발하려면 차선이 이만큼 연속으로 확실해야 함
# start_key에서 보내는 조정: 이름 -> (파라미터, 변화량, 최소, 최대)
TUNING = {
    'stronger': ('steer_per_deg', 0.1, 1.2, 3.5),
    'weaker': ('steer_per_deg', -0.1, 1.2, 3.5),
    'left': ('steer_center', -1.0, 80.0, 100.0),
    'right': ('steer_center', 1.0, 80.0, 100.0),
    'inner': ('line_trace_m', 0.03, 0.0, 0.18),
    'outer': ('line_trace_m', -0.03, 0.0, 0.18),
}


class TrackDrive(Node):
    def __init__(self):
        super().__init__('track_drive')
        defaults = {
            'enable_motion': True,      # false: 판단만 하고 /motor는 보내지 않음
            'camera_timeout_s': 0.40,   # 이 시간 넘게 영상이 없으면 정지
            'lidar_timeout_s': 0.50,    # 이 시간 넘게 스캔이 없으면 정지
            'lidar_front_deg': 180.0,   # 차량 정면 방향의 라이다 각도 (이 차량은 0°가 뒤쪽)
            'drive_speed': 99,          # 기본 전진 속도
            'wait_for_start': True,     # true: start_key에서 키를 눌러야 출발
            'lookahead_m': 0.65,        # 뒷바퀴 축에서 조향 목표점까지 거리 (빠르게 달릴 땐 0.85 정도로 키움)
            'wheelbase_m': 0.27,        # 앞뒤 바퀴 축 사이 거리
            'camera_to_rear_axle_m': 0.35,
            'steer_per_deg': 2.2,       # 클수록 코너에서 많이 꺾음 (start_key의 + - 키로 조정)
            'steer_center': 90.0,       # 직진할 때의 조향값 (start_key의 [ ] 키로 조정)
            'start_confidence': 0.5,    # 출발할 때 필요한 차선 신뢰도 (달리는 중에는 더 낮아도 됨)
            'lane_lost_stop_s': 0.5,    # 차선을 이 시간 넘게 놓치면 정지
            'line_trace_m': 0.15,       # 1랩에서 차로 중앙보다 안쪽 선으로 붙는 거리 (0: 중앙, 0.18: 선이 정확히 차 가운데)
            'cone_hold_s': 4.0,         # 라바콘이 화면에서 사라진 뒤 차로 중앙을 유지하는 시간 (라이다가 못 봤을 때)
            'cone_lidar': True,         # 라이다로도 안쪽 선 옆 라바콘을 확인
            'cone_clear_s': 1.0,        # 라이다로 라바콘을 지나친 것을 확인한 뒤 기다리는 시간
            'lidar_to_camera_m': 0.08,  # 라이다에서 카메라까지 앞쪽 거리
            'cone_road': True,          # 체커보드를 지나 앞 차로가 막혀 있으면 라이다로 라바콘 길을 주행
            'cone_side_m': 0.07,        # 체커보드에 다가갈 때 차로 중앙에서 오른쪽으로 비키는 거리 (라바콘 길로 꺾을 자리)
            'cone_speed': 99,           # 라바콘 길에서의 전진 속도
            'max_wheel_deg': 25.0,      # 조향을 끝까지(45) 꺾었을 때의 앞바퀴 각도 (라바콘 길에서 씀)
            'red_stop': True,           # 빨간불이면 체커보드 앞에서 정지, 초록불에 출발
            'stop_gap_m': 0.11,         # 정지했을 때 카메라와 체커보드 사이 거리 (크게 하면 더 일찍 섬)
            'stop_delay_s': 0.1,        # 영상 지연과 차가 서는 데 걸리는 시간
        }
        self.config = {name: self.declare_parameter(name, value).value for name, value in defaults.items()}

        self.bridge = CvBridge()
        self.image = None           # 최신 카메라 영상 (BGR, numpy)
        self.scan = None            # 최신 LaserScan 메시지
        self.camera_at = self.lidar_at = -math.inf
        self.lane = LaneTracker()
        self.lane_image = None      # 차선 인식에 마지막으로 쓴 영상
        self.lane_at = -math.inf    # 차선을 마지막으로 찾은 시각
        self.signal = RedStop(self.config['stop_gap_m'], self.config['stop_delay_s'])
        self.sure_frames = 0        # 차선이 연속으로 확실했던 영상 수
        self.lane_checked = False   # 출발 후 차선을 확실히 확인했으면 True
        self.first_lap = True       # True: 안쪽 선을 따라 달림, False: 차로 중앙
        self.inner = 0.0            # 지금 목표로 하는 안쪽 이동 거리 (m)
        self.inner_at = -math.inf
        self.cone_camera_at = self.cone_lidar_at = -math.inf    # 안쪽 선 옆 라바콘을 마지막으로 본 시각
        self.cone_scan = None       # 라바콘 확인에 마지막으로 쓴 스캔
        self.cone_hits = deque(maxlen=4)
        self.road = ConeRoad(self.config['wheelbase_m'], self.config['camera_to_rear_axle_m'],
                             self.config['camera_to_rear_axle_m'] - self.config['lidar_to_camera_m'],
                             self.config['max_wheel_deg'])
        self.straight = deque(maxlen=15)    # 체커보드 앞에서 본 차로의 (offset, heading)
        self.road_scan = None       # 라바콘 길에서 마지막으로 쓴 스캔
        self.straight_now = (0.0, 0.0)
        self.ready_wheel = 0.0      # 빨간불에 서 있는 동안의 앞바퀴 각도
        self.road_at = None
        self.road_exit_at = None    # 라바콘 길을 나와 차로를 찾기 시작한 시각
        self.road_hits = 0          # 범퍼 바로 앞에 물체가 연속으로 보인 횟수
        # 앞바퀴 각도 예상값 (rad, 왼쪽 +). 보낸 명령은 stop_delay_s 뒤에 바퀴에 나타난다고 봄
        delay = max(round(self.config['stop_delay_s'] / MOTOR_PERIOD_S), 0)
        self.wheels = deque([0.0] * (delay + 1), maxlen=delay + 1)
        self.lane_ms = 0.0          # 영상 처리 시간 (최근 가장 느린 값, 서서히 줄어듦)
        self.started = not self.config['wait_for_start']
        self.started_at = time.monotonic()

        self.motor_pub = None
        if self.config['enable_motion']:
            self.motor_pub = self.create_publisher(Int16MultiArray, 'motor_topic', 1)
        self.status_pub = self.create_publisher(String, '/hanyang_finals/status', 1)
        self.create_subscription(Image, 'camera_topic', self.on_image, QoSProfile(
            depth=1, reliability=qos_profile_sensor_data.reliability))
        self.create_subscription(LaserScan, 'lidar_topic', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, '/hanyang_finals/start', self.on_start, 1)
        self.create_subscription(String, '/hanyang_finals/tune', self.on_tune, 10)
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

    def on_start(self, message):
        if message.data != self.started:
            self.started = message.data
            self.road.reset()           # 정지하면 라바콘 길 주행도 끝냄
            self.road_exit_at = None
            if self.started:            # 출발 위치에서 차선을 새로 찾은 뒤 움직임
                self.lane.reset()
                self.signal.reset()
                self.sure_frames, self.lane_checked = 0, False
                self.first_lap, self.inner = True, 0.0
                self.started_at = time.monotonic()
                self.lane_image, self.lane_at = None, -math.inf
            self.get_logger().info('출발' if self.started else '정지')

    def on_tune(self, message):
        if message.data in TUNING:
            name, step, low, high = TUNING[message.data]
            self.config[name] = round(min(max(self.config[name] + step, low), high), 2)
            self.get_logger().info(f'조향 조정: steer_per_deg: {self.config["steer_per_deg"]}, '
                                   f'steer_center: {self.config["steer_center"]}, '
                                   f'line_trace_m: {self.config["line_trace_m"]} (유지하려면 drive.yaml에 적기)')

    def scan_points(self, scan):
        """유효한 라이다 점을 차량 좌표(m)로: x 앞(+), y 왼쪽(+)."""
        distances = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + np.arange(distances.size) * scan.angle_increment
        bearings = angles - math.radians(self.config['lidar_front_deg'])
        valid = np.isfinite(distances) & (distances >= scan.range_min) & (distances <= scan.range_max)
        return distances[valid] * np.cos(bearings[valid]), distances[valid] * np.sin(bearings[valid])

    # ------------------------------------------------------------------ 주행 판단
    def cone_near(self, now):
        """안쪽 선 옆에 라바콘이 있거나 아직 다 지나치지 않았으면 True."""
        if now - self.cone_lidar_at < self.config['cone_clear_s']:
            return True
        # 카메라에서 사라진 뒤 라이다가 이어서 봤다면, 라이다에서도 사라졌을 때 지나친 것
        passed = self.cone_lidar_at > self.cone_camera_at + 0.3
        return not passed and now - self.cone_camera_at < self.config['cone_hold_s']

    def inner_offset(self, now):
        """차로 중앙에서 왼쪽으로 옮겨 달릴 거리(m).

        1랩(line): 안쪽 선을 차 밑에 두고 달림. 라바콘이 가깝거나 빨간불이 보이는 동안은 중앙(0).
        빨간불이 켜진 체커보드에 오거나 한 바퀴를 돌면 중앙 주행(center)으로 바뀌고, 다시 출발할 때까지 유지.
        """
        signal = self.signal
        red = signal.light == 'red' and now - signal.light_at < 1.5
        at_checker = signal.remaining is not None
        if at_checker and (red or now - self.started_at > LAP_MIN_S):
            self.first_lap = False
        target = 0.0
        if self.started and self.first_lap and not red and not self.cone_near(now):
            target = self.config['line_trace_m']
        if self.started and self.config['cone_road'] and at_checker and not self.first_lap:
            target = -self.config['cone_side_m']
        step = min(now - self.inner_at, 0.1)
        self.inner_at = now
        self.inner += float(np.clip(target - self.inner, -0.25 * step, 0.12 * step))  # 돌아올 때는 더 빠르게
        return self.inner

    def wheel_command(self, angle):
        """앞바퀴 각도(rad, 왼쪽 +)를 조향 명령으로."""
        return self.config['steer_center'] - 45 / self.config['max_wheel_deg'] * math.degrees(angle)

    def follow_cones(self, image, scan, now):
        """라바콘 지도와 차 위치를 갱신. 라바콘 길을 달리는 중이면 (steer, speed, state), 아니면 None."""
        road = self.road
        elapsed = 0.0 if self.road_at is None else min(now - self.road_at, 0.3)
        self.road_at = now
        new_scan = scan is not self.road_scan
        if new_scan:
            self.road_scan = scan
            x, y = self.scan_points(scan)
            cones = find_cones(x, y)
        remaining = self.signal.remaining
        if not road.active and remaining is not None and remaining < 0.35:     # 체커보드 앞: 위치의 기준
            if new_scan:
                offset, heading = np.median(self.straight, axis=0) if self.signal.stopped and self.straight else self.straight_now
                road.begin(cones, offset, heading, remaining, 0.0 if self.signal.stopped else self.signal.speed)
                self.ready_wheel = 0.0
                if self.signal.stopped and road.ahead_count >= 3:       # 서 있는 동안 바퀴를 미리 돌려 둠
                    road.enter()
                    road.active = False
                    self.ready_wheel = road.wheel_angle()
            return None
        self.straight.clear()
        if not road.tracking:
            return None
        road.move(list(self.wheels), elapsed, MOTOR_PERIOD_S)
        if new_scan:
            begin = time.perf_counter()
            road.locate(cones, self.wheels[0], now, max(float(scan.scan_time), 0.0) or 0.137)
            road.move(list(self.wheels), 0.0, MOTOR_PERIOD_S)
            if road.active:
                road.plan()
                self.lane_ms = max((time.perf_counter() - begin) * 1000, self.lane_ms * 0.95)
                front = (x > 0.05) & (x < 0.15) & (np.abs(y) < 0.07)
                self.road_hits = self.road_hits + 1 if front.any() else 0
        if not road.active:
            if road.ahead_count >= 3 and self.started and not self.signal.stopped:
                road.enter()
                self.first_lap = False
            else:
                if road.pose[0] > 2.7:      # 막힌 곳 없이 첫 코너까지 감
                    road.reset()
                return None
        if image is not self.lane_image:
            self.lane_image = image
            expected = road.expected_lane()
            if expected is None:
                self.sure_frames = 0
            else:
                if self.road_exit_at is None:
                    self.road_exit_at = now
                self.lane.lane, self.lane.first, self.lane.lost_frames = expected, False, 4     # 4: 조금 넓게 찾음
                sure = self.lane.update(image) and self.lane.confidence > self.config['start_confidence']
                near = np.abs(self.lane.lane - expected)[:2] < (0.25, 0.45)
                self.sure_frames = self.sure_frames + 1 if sure and near.all() else 0
                if self.sure_frames >= START_FRAMES:
                    self.lane_at = now
                    self.road_exit_at = None
                    road.reset()
                    return None
        steer = self.wheel_command(road.wheel_angle())
        info = f'cones={int((road.counts >= 3).sum())} gap={road.clearance * 100:.0f}cm wheel={self.config["max_wheel_deg"] * road.turn_gain:.0f} {self.lane_ms:.0f} ms'
        if self.road_hits >= 2:
            return steer, NEUTRAL[1], f'cone_blocked {info}'
        if self.road_exit_at is not None and now - self.road_exit_at > 6.0:
            return NEUTRAL[0], NEUTRAL[1], f'lane_lost {info}'
        return steer, self.config['cone_speed'], f'cone_road {info}'

    def compute_command(self, image, scan):
        """1랩은 안쪽 선, 그 뒤는 차로 중앙을 따라 주행하고 빨간불이면 체커보드 앞에서 정지, 차로가 막혔으면 라바콘 길로. 반환: (steer, speed, state)

        image: 최신 카메라 영상 (numpy, BGR, 640x480)
        scan:  최신 sensor_msgs/LaserScan (안쪽 선 옆 라바콘 확인에 씀)
        """
        now = time.monotonic()
        if self.config['cone_road']:
            command = self.follow_cones(image, scan, now)
            if command:
                return command
        if image is not self.lane_image:    # 제어(30 Hz)가 카메라(20 Hz)보다 빨라 새 영상만 처리
            self.lane_image = image
            begin = time.perf_counter()
            found = self.lane.update(image)
            if found:
                self.lane_at = now
            sure = found and self.lane.confidence > self.config['start_confidence']
            self.sure_frames = self.sure_frames + 1 if sure else 0
            if self.lane.first:             # 오래 놓쳐 처음부터 다시 찾는 중
                self.lane_checked = False
            self.signal.look(image, self.lane.lane, now)
            if self.signal.remaining is not None and self.config['cone_road']:
                self.straight_now = straight_lane(self.lane)
                if self.signal.stopped:
                    self.straight.append(self.straight_now)
            if cone_beside_lane(image, self.lane.lane):
                self.cone_camera_at = now
            self.lane_ms = max((time.perf_counter() - begin) * 1000, self.lane_ms * 0.95)

        if self.config['cone_lidar'] and scan is not self.cone_scan:
            self.cone_scan = scan
            x, y = self.scan_points(scan)
            self.cone_hits.append(object_beside_lane(x - self.config['lidar_to_camera_m'], y, self.lane.lane))
            if self.cone_hits[-1] and sum(self.cone_hits) >= 2:     # 한 번 튄 점은 무시
                self.cone_lidar_at = now

        angle = pursuit_angle(self.lane.lane, self.config['lookahead_m'],
                              self.config['wheelbase_m'], self.config['camera_to_rear_axle_m'],
                              self.inner_offset(now))
        steer = self.config['steer_center'] - self.config['steer_per_deg'] * angle
        light = self.signal.light if now - self.signal.light_at < 1.5 else '-'
        info = f'mode={"line" if self.first_lap else "center"} light={light}'
        if self.signal.remaining is not None:
            info += f' checker={self.signal.remaining:.2f}m'
        seen = [name for name, at in (('camera', self.cone_camera_at), ('lidar', self.cone_lidar_at)) if now - at < 0.3]
        if seen:
            info += f' cone={"+".join(seen)}'
        if self.signal.remaining is not None and self.road.ahead_count >= 3:
            info += f' ahead=cone cones={int((self.road.counts >= 3).sum())}'
        if abs(self.inner) > 0.005:
            info += f' inner={self.inner:.2f}m'
        info += f' {self.lane_ms:.0f} ms'
        if self.started and self.config['red_stop'] and self.signal.should_stop(now):
            self.first_lap = False
            return self.wheel_command(self.ready_wheel), NEUTRAL[1], f'red_stop {info}'
        lost_for = now - self.lane_at
        if lost_for > self.config['lane_lost_stop_s']:
            return NEUTRAL[0], NEUTRAL[1], 'lane_lost'
        if not self.lane_checked and self.sure_frames < START_FRAMES:
            return NEUTRAL[0], NEUTRAL[1], f'lane_check conf={self.lane.confidence:.2f} (steer would be {steer:.0f}, {info})'
        if not self.started:
            return NEUTRAL[0], NEUTRAL[1], f'ready (steer would be {steer:.0f}, {info})'
        self.lane_checked = True
        state = 'lane_hold' if self.lane.lost_frames else 'lane'
        return steer, self.config['drive_speed'], f'{state} conf={self.lane.confidence:.2f} {info}'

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
                if not self.started:        # 어떤 판단이든 출발 전이거나 정지 키를 눌렀으면 서 있음
                    speed = NEUTRAL[1]
                steer = int(np.clip(round(steer), *STEER_RANGE))
                speed = int(np.clip(round(speed), *SPEED_RANGE))
            except Exception as exc:  # 알고리즘 오류가 나도 차량은 멈추도록
                self.get_logger().error(f'compute_command failed: {exc!r}', throttle_duration_sec=1.0)
                steer, speed, state = *NEUTRAL, 'error'
        # 바퀴는 한 번에 MAX_STEER_STEP까지만 움직임
        goal = math.radians((self.config['steer_center'] - steer) * self.config['max_wheel_deg'] / 45)
        step = math.radians(MAX_STEER_STEP * self.config['max_wheel_deg'] / 45)
        self.wheels.append(self.wheels[-1] + float(np.clip(goal - self.wheels[-1], -step, step)))
        if self.motor_pub:
            self.motor_pub.publish(Int16MultiArray(data=[steer, speed]))
        prefix = '' if self.motor_pub else 'preview '
        self.status_pub.publish(String(data=f'{prefix}{state} | steer={steer} speed={speed}'))

    def stop(self):
        if self.motor_pub:
            self.motor_pub.publish(Int16MultiArray(data=list(NEUTRAL)))


def main(args=None):
    spin_node(TrackDrive, args)
