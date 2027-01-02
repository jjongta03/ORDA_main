"""신호등 색과 체커보드까지 거리 인식, 빨간불 정지 판단 (ROS 없이도 동작).

신호등: 켜진 불은 가운데가 하얗게 타므로 테두리에 번진 색과, 아래위의 검은 몸체로 구분
        (라바콘, 소화기, 속도 표지판은 아래위가 검지 않음)
정지 위치: 체커보드가 카메라에 보이는 동안 거리와 속도를 재고,
           화면 아래로 사라진 뒤에는 그 속도로 남은 거리를 계산
"""

from collections import deque

import cv2
import numpy as np

from hanyang_finals.lane import X_REF, center_point, ground_to_pixel


LIGHT_ROWS = 230            # 신호등을 찾는 영상 위쪽 범위
SAME_LIGHT_PX = 100         # 초록불은 방금 본 빨간불과 이만큼 이내의 가로 위치에서만 인정
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))


def find_light(image):
    """(색, 불빛 지름 px, 가로 위치 px)를 반환. 색은 'red', 'green' 또는 None (주황불은 None)."""
    top = image[:LIGHT_ROWS]
    blue, green, red = cv2.split(top)
    lit = (cv2.min(cv2.min(blue, green), red) > 200).astype(np.uint8)
    black = cv2.max(cv2.max(blue, green), red) < 75
    count, labels, stats, centers = cv2.connectedComponentsWithStats(lit)
    best = (None, 0, 0.0)
    for i in range(1, count):
        x, y, w, h, area = stats[i]
        size = max(w, h)
        if not (4 <= min(w, h) and size <= 48 and 0.45 < w / h < 2.2 and area > 0.5 * w * h):
            continue
        if size <= best[1]:
            continue
        column = slice(max(0, int(centers[i][0] - size / 2)), int(centers[i][0] + size / 2) + 1)

        def blackness(near, far):
            rows = slice(max(0, int(centers[i][1] + near * size)), max(0, int(centers[i][1] + far * size)))
            part = black[rows, column]
            return part.mean() if part.size > 6 else 0.0

        below, above = blackness(0.9, 3.0), blackness(-3.0, -0.9)
        if max(below, above) < 0.25:
            continue
        pad = size // 2 + 3
        window = (slice(max(0, y - pad), y + h + pad), slice(max(0, x - pad), x + w + pad))
        blob = (labels[window] == i).astype(np.uint8)
        grow = max(1, round(size * 0.15))
        ring = cv2.dilate(blob, KERNEL, iterations=grow + 1) - cv2.dilate(blob, KERNEL)
        b, g, r = (float(v) for v in top[window][ring > 0].mean(axis=0))
        if r - g > 60 and b - g > 2 and below > 0.5:
            best = ('red', size, float(centers[i][0]))
        elif g - r > 20 and g - b > 15 and above > 0.5:
            best = ('green', size, float(centers[i][0]))
    return best


class CheckerFinder:
    """차로 중앙선을 따라 앞을 훑어 체커보드의 가까운 쪽 끝까지 거리(카메라 기준 m)를 찾음."""

    STEP = 0.01

    def __init__(self):
        self.along = np.arange(0.30, 1.25, self.STEP)
        self.across = np.linspace(-0.13, 0.13, 27)

    def find(self, image, lane):
        x, y = center_point(self.along - X_REF, lane)
        heading = lane[1] + lane[2] * (self.along - X_REF)
        gx = x[:, None] - np.sin(heading)[:, None] * self.across
        gy = y[:, None] + np.cos(heading)[:, None] * self.across
        if gx.min() < 0.1:
            return None
        u, v = ground_to_pixel(gx, gy)
        patch = cv2.remap(image, u.astype(np.float32), v.astype(np.float32), cv2.INTER_LINEAR,
                          borderMode=cv2.BORDER_CONSTANT)
        low, high = patch.min(axis=2).astype(int), patch.max(axis=2).astype(int)
        floor = np.median(high)
        white = (low > max(floor + 45, 130)) & (high - low < 70)
        share = white.mean(axis=1)
        flips = np.abs(np.diff(white.astype(int), axis=1)).sum(axis=1)
        row = (share > 0.2) & (share < 0.8) & (flips >= 3) & (flips <= 9)
        # 체커보드는 흰 칸이 엇갈린 두 줄(합쳐서 약 10 cm)
        for i in np.flatnonzero(row[:-9]):
            if row[i:i + 10].mean() < 0.7:
                continue
            near, far = white[i:i + 4].mean(axis=0) > 0.5, white[i + 5:i + 9].mean(axis=0) > 0.5
            if (near != far).mean() > 0.7:
                return float(x[i])
        return None


class RedStop:
    """빨간불이면 체커보드 앞에서 멈추고, 초록불이 켜지면 다시 출발."""

    def __init__(self, gap, delay):
        self.gap = gap                  # 카메라(앞범퍼)와 체커보드 사이에 남길 거리 (m)
        self.delay = delay              # 영상 지연 + 차가 서는 데 걸리는 시간 (초)
        self.checker = CheckerFinder()
        self.reset()

    def reset(self):
        self.stopped = False
        self.light = None               # 확정된 신호등 색
        self.light_at = -np.inf
        self.red_x, self.red_at = None, -np.inf
        self.recent = deque(maxlen=5)
        self.seen = deque(maxlen=20)    # (시각, 체커보드까지 거리)
        self.remaining = None           # 지금 체커보드까지 남은 거리 (못 봤으면 None)
        self.speed = 0.0
        self.moved_at = None

    def look(self, image, lane, now):
        """새 영상 한 장 반영."""
        color, _, x = find_light(image)
        if color == 'red':
            self.red_x, self.red_at = x, now
        elif color == 'green' and (self.stopped or now - self.red_at < 1.5):
            # 초록 라바콘 등을 초록불로 착각해 빨간불에 출발하지 않도록
            if self.red_x is not None and abs(x - self.red_x) > SAME_LIGHT_PX:
                color = None
        self.recent.append(color)
        for name in ('red', 'green'):
            if color == name and self.recent.count(name) >= 3:
                self.light, self.light_at = name, now
        distance = self.checker.find(image, lane)
        if distance is None:
            return
        # 새 체커보드이거나 거리가 갑자기 튀면 처음부터 다시 잼
        if self.seen and (now - self.seen[-1][0] > 1.0 or abs(distance - self.seen[-1][1]) > 0.25):
            self.seen.clear()
        self.seen.append((now, distance))
        if len(self.seen) >= 5:
            times, distances = np.array(self.seen).T
            slope = np.polyfit(times - now, distances, 1)[0] if times[-1] > times[0] else 0.0
            self.speed = float(np.clip(-slope, 0.0, 2.0))
            self.remaining = float(np.median(distances[-5:] - self.speed * (now - times[-5:])))

    def should_stop(self, now):
        """제어 주기마다 호출. 멈춰 있어야 하면 True."""
        elapsed = 0.0 if self.moved_at is None else min(now - self.moved_at, 0.1)
        self.moved_at = now
        if self.stopped:
            if self.light == 'green':
                self.stopped = False
                self.seen.clear()
                self.remaining = None
            return self.stopped
        if self.remaining is None:
            return False
        if now > self.seen[-1][0]:       # 체커보드가 안 보이는 동안은 마지막 속도로 계산
            self.remaining -= self.speed * elapsed
        if self.remaining < -0.05:                  # 이미 지나감
            self.seen.clear()
            self.remaining = None
        elif (self.remaining <= self.gap + self.speed * self.delay
              and self.light == 'red' and now - self.light_at < 1.5):
            self.stopped = True
        return self.stopped
