"""차선 인식과 조향 계산 (ROS 없이도 동작).

1. 영상에서 밝은 선만 남기고 라바콘 색은 제외
2. 바닥 좌표(m)로 변환: x 앞(+), y 왼쪽(+), 원점은 카메라 바로 아래 바닥
3. "차로 중앙을 지나는 원호" 하나를 찾음. 선은 원호에서 좌우로 차로 폭의 절반 거리에 있으므로
   한쪽 선만 보이거나 점선이어도 중앙을 알 수 있음
4. 중앙선 위 앞쪽 목표점을 향해 조향 (pure pursuit)
"""

import math

import cv2
import numpy as np


# 카메라 보정값: camera_1229_175713 녹화의 직선 구간과 체커보드로 추정 (640x480).
# 카메라 각도를 건드렸다면 HORIZON_Y부터 다시 맞춰야 합니다.
FOCAL_PX = 646.0
HORIZON_Y = 12.0
CENTER_X = 320.0
LANE_WIDTH = 0.365      # 양쪽 선의 중심 사이 거리 (트랙 도면)
CAMERA_HEIGHT = 0.252   # 영상에서 잰 비율(차로 폭 = 높이의 1.45배)로 계산

X_REF = 0.45            # 원호의 위치와 방향을 나타내는 기준 거리 (카메라 앞, m)
CELL = 0.01
X_RANGE = (0.29, 1.25)
Y_RANGE = (-0.60, 0.60)
LINE_SIGMA = 0.024
MAX_POINTS = 180
MIN_CELLS = 45


def ground_to_pixel(x, y):
    """바닥 좌표(m) -> 영상 픽셀 (u, v)."""
    pitch_tan = (240.0 - HORIZON_Y) / FOCAL_PX
    below = (FOCAL_PX + pitch_tan * (240.0 - HORIZON_Y)) / (np.asarray(x) / CAMERA_HEIGHT + pitch_tan)
    return CENTER_X - np.asarray(y) / CAMERA_HEIGHT * below * math.cos(math.atan(pitch_tan)), HORIZON_Y + below


def signed_distance(x, y, lane):
    """점에서 원호까지의 거리(왼쪽 +). lane = (offset, heading, curvature), 배열도 가능."""
    offset, heading, curvature = lane
    dx, dy = x - X_REF, y - offset
    along = np.cos(heading) * dx + np.sin(heading) * dy
    left = -np.sin(heading) * dx + np.cos(heading) * dy
    a = curvature * (along ** 2 + left ** 2) - 2 * left
    return -a / (1 + np.sqrt(np.maximum(1 + curvature * a, 0)))


def center_point(distance, lane):
    """기준점에서 원호를 따라 distance(m)만큼 간 중앙선 위의 점."""
    offset, heading, curvature = lane
    half = curvature * distance / 2
    chord = distance * np.sinc(half / np.pi)
    return X_REF + chord * np.cos(heading + half), offset + chord * np.sin(heading + half)


class LaneTracker:
    def __init__(self):
        xs = np.arange(*X_RANGE, CELL)
        ys = np.arange(*Y_RANGE, CELL)
        grid_x, grid_y = np.meshgrid(xs, ys, indexing='ij')
        u, v = ground_to_pixel(grid_x, grid_y)
        inside = (u >= 2) & (u < 638) & (v >= 2) & (v < 478)
        self.grid_x, self.grid_y = grid_x[inside], grid_y[inside]
        self.u, self.v = u[inside].astype(int), v[inside].astype(int)
        self.reset()

    def reset(self):
        self.lane = np.zeros(3)
        self.confidence = 0.0
        self.points = np.empty((0, 2), np.float32)
        self.weights = np.empty(0, np.float32)
        self.line_cells = 0.0       # 선으로 보이는 1 cm 칸의 수 (멀수록 작게 셈)
        self.lost_frames = 0
        self.first = True           # 이전 위치 정보 없이 처음 찾는 중

    def line_points(self, image):
        """밝은 선 위의 점들을 바닥 좌표로."""
        colors = cv2.GaussianBlur(image, (3, 3), 0)[self.v, self.u]
        hsv = cv2.cvtColor(colors[None], cv2.COLOR_BGR2HSV)[0].astype(int)
        hue, sat, val = hsv.T
        floor = np.median(val)
        threshold = max(floor + 45, (floor + np.percentile(val, 99)) / 2)
        yellow = (hue >= 12) & (hue <= 38)
        line = (val > threshold) & ((sat < 70) | yellow)
        points = np.column_stack((self.grid_x[line], self.grid_y[line])).astype(np.float32)
        self.line_cells = len(points)
        if len(points) > MAX_POINTS:
            points = points[np.linspace(0, len(points) - 1, MAX_POINTS).astype(int)]
        # 가까운 선일수록 믿음 (멀리는 매트 가장자리나 의자 다리가 섞임)
        weights = np.minimum((0.4 / points[:, 0]) ** 2, 1.0) if len(points) else np.empty(0, np.float32)
        self.line_cells *= float(weights.mean()) if len(points) else 0.0
        self.weights = weights / max(weights.sum(), 1e-6)
        return points

    def _search(self, center, spans, counts, prior, widen):
        axes = [c + np.linspace(-s, s, n) for c, s, n in zip(center, spans, counts)]
        lanes = np.stack(np.meshgrid(*axes, indexing='ij')).reshape(3, -1).astype(np.float32)
        lanes[2] = np.clip(lanes[2], -1.6, 1.6)
        distance = np.abs(signed_distance(self.points[:, :1], self.points[:, 1:], lanes))
        on_line = np.exp(-((distance - LANE_WIDTH / 2) / LINE_SIGMA) ** 2)
        on_line = self.weights @ on_line
        in_lane = self.weights @ (distance < LANE_WIDTH / 2 - 0.06).astype(np.float32)
        limits = np.array([[0.12], [0.35], [1.2]]) * widen
        jump = (((lanes - prior[:, None]) / limits) ** 2).sum(axis=0)
        score = on_line - 0.4 * in_lane - 0.05 * jump
        if self.first:
            # 선이 하나만 보이면 왼쪽/오른쪽 선을 구분할 수 없으므로 차가 차로 안에 있다고 봄
            outside = np.abs(signed_distance(0.0, 0.0, lanes)) - 0.08
            score = score - 2.0 * np.maximum(outside, 0)
        best = np.argmax(score)
        return lanes[:, best].astype(float), float(on_line[best])

    def update(self, image):
        """새 영상 한 장을 반영. 차선을 믿을 수 있으면 True."""
        self.points = self.line_points(image)
        self.confidence = 0.0
        found = False
        if self.line_cells >= 15:
            # 놓친 동안에는 직전 위치 주변을 점점 넓게 다시 찾음
            widen = min(1 + 0.25 * self.lost_frames, 3.0)
            prior = self.lane
            counts = (7, 9, 7) if widen == 1 else (13, 15, 9)
            center, reach = prior, np.array((0.13, 0.36, 1.1)) * widen
            if self.first:                  # 코너(왼쪽으로만 돎) 중간에서 출발하는 경우까지 찾음
                widen, counts = 4.0, (17, 17, 7)
                center, reach = np.array((0.15, 0.35, 0.4)), np.array((0.50, 0.85, 1.0))
            lane, _ = self._search(center, reach, counts, prior, widen)
            spans = np.array((0.04, 0.09, 0.35)) * (1 if widen == 1 else 1.4)
            for _ in range(3):
                lane, self.confidence = self._search(lane, spans, (5, 5, 5), prior, widen)
                spans = spans / 2.5
            # 옆 차로 선이 많이 보여도 우리 차로 선이 충분히 길게 맞으면 인정
            found = self.confidence > 0.45 or (
                self.confidence > 0.25 and self.confidence * self.line_cells > MIN_CELLS)
        if found:
            self.lane = lane if self.lost_frames else prior + 0.8 * (lane - prior)
            self.lost_frames = 0
            self.first = False
        else:
            self.lost_frames += 1
            if self.lost_frames > 40:   # 2초 넘게 놓쳤으면 정면 차로부터 다시 찾음
                self.lane = np.zeros(3)
                self.first = True
        return found


def straight_lane(tracker):
    """직선 구간에서 차로를 곧은 선으로 맞춤 (굽은 정도까지 구하는 것보다 방향이 정확함). 반환: (offset, heading)"""
    offset, heading = tracker.lane[0], tracker.lane[1]
    x, y = tracker.points[:, 0] - X_REF, tracker.points[:, 1]
    for reach in (0.08, 0.05, 0.04):
        side = y - offset - math.tan(heading) * x
        line = np.where(side > 0, 1, -1) * LANE_WIDTH / 2 / math.cos(heading)
        use = np.abs(side - line) < reach
        if use.sum() < 20 or np.ptp(x[use]) < 0.3:
            break
        root = np.sqrt(tracker.weights[use])
        a = np.column_stack((np.ones(use.sum()), x[use])) * root[:, None]
        offset, slope = np.linalg.lstsq(a, (y - line)[use] * root, rcond=None)[0]
        heading = math.atan(slope)
    return float(offset), float(heading)


def offset_point(distance, lane, left):
    """중앙선을 따라 distance만큼 간 곳에서 왼쪽으로 left(m)만큼 떨어진 점."""
    x, y = center_point(distance, lane)
    heading = lane[1] + lane[2] * distance
    return x - np.sin(heading) * left, y + np.cos(heading) * left


def cone_beside_lane(image, lane):
    """앞쪽 안쪽(왼쪽) 선 바로 옆에 초록 라바콘이 있으면 True."""
    along = np.arange(0.30, 1.75, 0.03)[:, None] - X_REF
    x, y = offset_point(along, lane, LANE_WIDTH / 2 + np.linspace(0.02, 0.20, 7))
    u, v = ground_to_pixel(np.maximum(x, 0.28), y)
    colors = cv2.remap(image, u.astype(np.float32), v.astype(np.float32), cv2.INTER_NEAREST, borderValue=0)
    hue, sat, val = cv2.split(cv2.cvtColor(colors, cv2.COLOR_BGR2HSV))
    green = (hue > 35) & (hue < 85) & (sat > 120) & (val > 90) & (x > 0.28)
    return bool((green.mean(axis=1) > 0.25).any())


def object_beside_lane(x, y, lane):
    """라이다 점(카메라 기준 m) 중 안쪽 선 옆이나 차 왼쪽 옆에 있는 것이 있으면 True."""
    ahead = (x > 0.3) & (x < 1.5)
    side = signed_distance(x, y, lane)
    beside_line = ahead & (side > LANE_WIDTH / 2 - 0.02) & (side < LANE_WIDTH / 2 + 0.20)
    # 카메라에 안 보이는 차 옆은 차로 곡선 대신 차 기준으로 봄 (뒤 범퍼 10 cm 뒤까지)
    beside_car = (x > -0.54) & (x <= 0.3) & (y > 0.11) & (y < 0.42)
    return bool((beside_line | beside_car).any())


def pursuit_angle(lane, lookahead, wheelbase, camera_to_rear_axle, left=0.0):
    """중앙선(또는 중앙선에서 왼쪽으로 left m) 위 목표점으로 가기 위한 앞바퀴 각도(도, 왼쪽 +)."""
    steps = np.linspace(-X_REF, 1.4 - X_REF, 141)
    x, y = offset_point(steps, lane, left)
    x = x + camera_to_rear_axle
    reach = np.hypot(x, y)
    i = int(np.argmin(np.abs(reach - lookahead)))
    return math.degrees(math.atan2(2 * wheelbase * y[i] / reach[i], reach[i]))


def draw(image, tracker, text=''):
    """확인용 그림: 초록=차로 중앙, 파랑=찾은 양쪽 선."""
    view = image.copy()
    distances = np.linspace(0.25 - X_REF, 1.4 - X_REF, 40)
    x, y = center_point(distances, tracker.lane)
    heading = tracker.lane[1] + tracker.lane[2] * distances
    for side, color in ((0, (0, 255, 0)), (0.5, (255, 80, 0)), (-0.5, (255, 80, 0))):
        px, py = x - np.sin(heading) * side * LANE_WIDTH, y + np.cos(heading) * side * LANE_WIDTH
        ok = px > 0.25
        line = np.column_stack(ground_to_pixel(px[ok], py[ok])).round().astype(np.int32)
        cv2.polylines(view, [line], False, color, 3)
    cv2.putText(view, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2)
    return view
