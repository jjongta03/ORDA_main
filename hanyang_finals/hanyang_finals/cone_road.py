"""라이다로 라바콘 길 통과 (ROS 없이도 동작).

1. 스캔에서 라바콘 크기의 점 묶음을 찾음
2. 지금까지 본 라바콘과 맞춰 차의 위치, 방향, 속도를 계산하고 새 라바콘은 지도에 추가
3. 차 크기와 회전 반경으로 갈 수 있는 길 중 라바콘에서 가장 여유 있는 길을 고름
4. 라바콘 길을 나오면 예상 차로 위치를 카메라 차선 인식에 넘겨 확인되면 끝

라바콘 배치는 외우지 않습니다. 트랙 모양(도면)은 입구 전 차로와 출구 뒤 차로의 위치에만 씁니다.
좌표(m): 트랙 중심이 원점, x는 출발 직선의 진행 방향, y는 왼쪽(트랙 안쪽). 차의 위치는 뒷바퀴 축 가운데.
"""

import math

import numpy as np

from hanyang_finals.lane import LANE_WIDTH, X_REF


HALF_X, HALF_Y, RADIUS = 2.47, 0.965, 0.9225     # 1차로 중앙선: 직선 길이의 절반, 코너 반지름
LANE_Y = -HALF_Y - RADIUS                        # 출발 직선의 중앙선
CHECKER_X = 0.94                                 # 체커보드의 가까운 쪽 끝
REAR, FRONT, HALF_WIDTH = -0.085, 0.355, 0.095   # 뒷바퀴 축에서 차체 끝까지
CONE_RADIUS = 0.085                              # 라바콘 받침 (한 변 약 16 cm)
STEP, DEPTH, BEAM = 0.13, 13, 60                 # 경로 탐색: 한 칸 길이, 칸 수, 남길 후보 수

BENDS, KEY = 7, (0.05, 0.05, 0.12)
TIGHT, SOFT, FENCE = 1.0, 0.008, 600.0
SPIN = -1    # 라이다가 도는 방향 (-1: 위에서 볼 때 시계 방향)
GAIN_HOLD = 0.3
SURE = 4                 # 입구 판단에는 이만큼 여러 번 본 라바콘만 씀
HOLD = (0.35, 0.35, 0.25)
TRACK_SIDE, TRACK_TURN = 12.0, 6.0


def track_left(x, y):
    """1차로 중앙선에서 트랙 안쪽(왼쪽)으로 떨어진 거리."""
    qx, qy = np.abs(x) - HALF_X, np.abs(y) - HALF_Y
    return RADIUS - np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) - np.minimum(np.maximum(qx, qy), 0)


def track_heading(x, y):
    """가장 가까운 중앙선의 진행 방향(rad). 출발 직선, 첫 코너, 왼쪽 직선, 둘째 코너 범위."""
    return np.arctan2(np.where(x > HALF_X, x - HALF_X, 0.0) + np.where((x <= HALF_X) & (np.abs(y) < HALF_Y), 1.0, 0.0),
                      np.where(np.abs(y) > HALF_Y, -np.sign(y) * (np.abs(y) - HALF_Y), 0.0))


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def find_cones(x, y):
    """라이다 점(라이다 기준 m)에서 라바콘 크기의 점 묶음 중심들. 반환: (N, 2)"""
    distance = np.hypot(x, y)
    near = (distance > 0.15) & (distance < 2.2)
    points = np.column_stack((x, y))[near]
    if not len(points):
        return np.empty((0, 2))
    points = points[np.argsort(np.arctan2(points[:, 1], points[:, 0]))]
    gaps = np.hypot(*(points - np.roll(points, 1, axis=0)).T) > 0.07
    groups = np.cumsum(gaps)
    groups[groups == groups[-1]] = 0 if not gaps[0] else groups[-1]
    cones = []
    for group in np.unique(groups):
        part = points[groups == group]
        if np.ptp(part, axis=0).max() < 0.12:
            center = part.mean(axis=0)
            cones.append(center * (1 + 0.01 / max(np.hypot(*center), 0.1)))
    return np.array(cones).reshape(-1, 2)


class ConeRoad:
    def __init__(self, wheelbase, camera_ahead, lidar_ahead, max_wheel_deg):
        self.wheelbase = wheelbase
        self.camera_ahead = camera_ahead
        self.lidar_ahead = lidar_ahead
        self.max_curvature = math.tan(math.radians(max_wheel_deg)) / wheelbase
        self.turn_sums = np.zeros(2)
        self.turn_gain = 1.0                # 실제로 도는 양 / 바퀴 각도로 예상한 양
        self.reset()

    def reset(self):
        self.tracking = False               # 체커보드에서부터 위치를 계산하는 중
        self.active = False                 # 라바콘 길을 달리는 중
        self.ahead_count = 0                # 차로를 막은 라바콘이 연속으로 보인 횟수
        self.pose = np.zeros(3)
        self.start = self.pose
        self.speed = 0.0
        self.cones = np.empty((0, 2))
        self.counts = np.empty(0, int)
        self.seen_at = np.empty(0, int)
        self.scans = 0
        self.fence = np.empty((0, 2))       # 들어가면 안 되는 곳을 막는 가상의 점
        self.path = None
        self.clearance = 0.0                # 고른 길에서 라바콘까지 가장 가까운 여유 (m)
        self.free_length = 0.0
        self.scan_pose = None
        self.turned = 0.0                   # 지난 스캔 뒤로 바퀴 각도로 예상한 회전량

    # ------------------------------------------------------------------ 시작
    def _check_ahead(self):
        """첫 코너 전 차로 가운데를 막은 라바콘이 있는지 세어 둠."""
        x = self.cones[:, 0]
        blocked = ((self.counts >= SURE) & (np.abs(track_left(x, self.cones[:, 1])) < 0.14)
                   & (x > self.pose[0] + FRONT + 0.2) & (x < 2.8)).any()
        self.ahead_count = self.ahead_count + 1 if blocked else 0

    def begin(self, cones, offset, lane_heading, checker_distance, speed):
        """체커보드 바로 앞에서 스캔마다 부름: 차로와 체커보드로 차 위치를 정하고 라바콘을 모음."""
        heading = -lane_heading
        camera_left = math.sin(lane_heading) * X_REF - math.cos(lane_heading) * offset
        self.pose = np.array([CHECKER_X - checker_distance - self.camera_ahead * math.cos(heading),
                              LANE_Y + camera_left - self.camera_ahead * math.sin(heading), heading])
        self.start = self.pose
        self.speed = speed
        self.tracking = True
        self.scans += 1
        world = self._to_track(cones, self.pose) if len(cones) else cones
        if len(cones) and len(self.cones):
            gap = np.hypot(*(world[:, None] - self.cones[None]).transpose(2, 0, 1))
            self._update_map(world, gap.min(axis=1) < 0.10, gap.argmin(axis=1))
        else:
            self._update_map(world, np.zeros(len(world), bool), None)
        self._check_ahead()

    def enter(self):
        """앞 차로가 막혀 있으므로 라바콘 길로 들어감."""
        self.active = True
        self._make_fence()
        self.plan()

    def _add(self, points, count):
        """트랙 안쪽과 1차로에 있는 것만 지도에 추가 (바깥의 신호등, 의자 다리 제외)."""
        points = points[track_left(points[:, 0], points[:, 1]) > -0.28]
        self.cones = np.vstack((self.cones, points))
        self.counts = np.append(self.counts, np.full(len(points), count))
        self.seen_at = np.append(self.seen_at, np.full(len(points), self.scans))

    def _update_map(self, world, matched, nearest):
        """이미 아는 라바콘은 위치를 평균하고, 새 라바콘은 추가하고, 잠깐 튄 점은 지움."""
        for i in np.flatnonzero(matched):
            j = nearest[i]
            self.counts[j] += 1
            self.seen_at[j] = self.scans
            self.cones[j] += (world[i] - self.cones[j]) / min(self.counts[j], 12)
        for i in np.flatnonzero(~matched):
            gap = np.hypot(*(self.cones - world[i]).T) if len(self.cones) else np.ones(1)
            j = int(gap.argmin())
            if gap[j] > 0.14:
                self._add(world[i:i + 1], 1)
            elif self.counts[j] == 1:       # 한 번 튄 점이 진짜 라바콘의 등록을 막지 않도록
                self.cones[j], self.seen_at[j] = world[i], self.scans
        keep = (self.counts >= 3) | (self.scans - self.seen_at < 6)
        self.cones, self.counts, self.seen_at = self.cones[keep], self.counts[keep], self.seen_at[keep]

    def _make_fence(self):
        cones = self.cones[self.counts >= SURE]
        left = cones[:, 1] - LANE_Y
        x = cones[:, 0]
        lane_cones = np.flatnonzero((np.abs(left) < 0.15) & (x > self.pose[0] + 0.5))
        red = cones[lane_cones[np.argmin(x[lane_cones])]] if len(lane_cones) else None
        if red is None and len(self.fence):
            return                          # 전에 정한 것을 그대로 씀
        if red is None:
            red = np.array([self.pose[0] + 1.3, LANE_Y])
        # 입구: 막은 라바콘 옆의 안쪽 라바콘(먼 쪽)과 그 앞의 라바콘(가까운 쪽) 사이
        beside = np.flatnonzero((left > 0.15) & (left < 0.5) & (np.abs(x - red[0]) < 0.40))
        far = cones[beside[np.argmin(np.abs(x[beside] - red[0]))]] if len(beside) else red + (-0.05, 0.28)
        before = np.flatnonzero((left > 0.15) & (left < 0.7) & (x > far[0] - 0.8) & (x < far[0] - 0.3))
        near = cones[before[np.argmin(left[before])]] if len(before) else far + (-0.52, 0.0)
        self.gate = (near + far) / 2
        line = lambda a, b: np.linspace(a, b, max(2, int(np.hypot(*np.subtract(b, a)) / 0.08) + 1))
        self.fence = np.vstack((
            line(red, (red[0], LANE_Y - 0.40)),                     # 막은 라바콘 오른쪽
            line(red, far),                                         # 막은 라바콘과 안쪽 라바콘 사이
            line((self.pose[0] - 0.3, near[1]), near)))             # 가까운 쪽 라바콘보다 안쪽

    # ------------------------------------------------------------------ 위치 계산
    def _to_track(self, points, pose):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x = points[:, 0] + self.lidar_ahead
        return np.column_stack((pose[0] + c * x - s * points[:, 1], pose[1] + s * x + c * points[:, 1]))

    def move(self, wheels, elapsed, period):
        """wheels: 앞바퀴 각도 예상값(rad, 왼쪽 +). [0]은 지금, 뒤로 갈수록 이미 보낸 명령으로 바뀔 값.

        elapsed초 뒤 위치를 예상하고, 보낸 명령이 모두 반영될 때의 위치(start)도 구함. 새 명령은 그때부터 먹힘."""
        self.pose = self._moved(self.pose, self.speed * elapsed, wheels[0])
        self.turned += self.speed * elapsed * math.tan(wheels[0]) / self.wheelbase
        self.start = self.pose
        for wheel in wheels[:-1]:
            self.start = self._moved(self.start, self.speed * period, wheel)

    def _moved(self, pose, distance, wheel_angle):
        turn = distance * math.tan(wheel_angle) / self.wheelbase * self.turn_gain
        middle = pose[2] + turn / 2
        return np.array([pose[0] + distance * math.cos(middle), pose[1] + distance * math.sin(middle), pose[2] + turn])

    def locate(self, cones, wheel_angle, now, scan_time):
        """새 스캔의 라바콘을 지도와 맞춰 위치를 고치고 지도를 넓힘."""
        age = scan_time / 2                 # 스캔은 한 바퀴 도는 동안 모은 값이라 정면은 이만큼 전의 모습
        cones = self._unskew(cones, wheel_angle, scan_time)
        self.scans += 1
        pose = self._moved(self.pose, -self.speed * age, wheel_angle)
        matched = np.zeros(len(cones), bool)
        if len(cones) and len(self.cones):
            # 속도가 바뀌면 예상이 앞뒤로 틀리므로 몇 가지 거리로 맞춰 보고 가장 잘 맞는 것을 고름
            results = [self._match(cones, self._moved(pose, shift, wheel_angle), abs(shift))
                       for shift in (0.0, -0.05, 0.05, 0.10)]
            _, pose, matched, nearest = max(results, key=lambda result: result[0])
            self._update_map(self._to_track(cones, pose), matched, nearest)
        elif len(cones):
            self._update_map(self._to_track(cones, pose), matched, None)
        if self.scan_pose is not None and matched.sum() >= 2:
            old, at = self.scan_pose
            if 0.03 < now - at < 0.5:
                ahead = (pose[:2] - old[:2]) @ (math.cos(pose[2]), math.sin(pose[2]))
                if matched.sum() >= 4 and self.speed > 0.15:
                    self.turn_sums += self.turned * wrap(pose[2] - old[2]), self.turned ** 2
                    self.turn_gain = float(np.clip((self.turn_sums[0] + GAIN_HOLD) / (self.turn_sums[1] + GAIN_HOLD), 0.7, 1.3))
                self.speed += 0.4 * (float(np.clip(ahead / (now - at), 0.0, 2.0)) - self.speed)
        self.scan_pose = (pose.copy(), now)
        self.turned = 0.0
        self.pose = self._moved(pose, self.speed * age, wheel_angle)
        self._check_ahead()

    def _unskew(self, cones, wheel_angle, scan_time):
        """한 바퀴 도는 동안 차가 움직인 만큼 옆과 뒤의 라바콘 위치를 정면을 잰 순간에 맞춤."""
        if not len(cones):
            return cones
        late = SPIN * np.arctan2(cones[:, 1], cones[:, 0]) / (2 * np.pi) * scan_time
        ahead = self.speed * late
        turn = ahead * math.tan(wheel_angle) / self.wheelbase * self.turn_gain
        x = cones[:, 0] + self.lidar_ahead
        return np.column_stack((ahead + np.cos(turn) * x - np.sin(turn) * cones[:, 1] - self.lidar_ahead,
                                np.sin(turn) * x + np.cos(turn) * cones[:, 1]))

    def _match(self, cones, guess, shift):
        """guess에서 시작해 라바콘이 지도와 겹치도록 위치를 맞춤. 반환: (점수, 위치, 맞은 것, 짝)"""
        pose = guess.copy()
        index = np.arange(len(cones))
        for reach in (0.13, 0.11, 0.09, 0.0):
            world = self._to_track(cones, pose)
            gap = np.hypot(*(world[:, None] - self.cones[None]).transpose(2, 0, 1))
            nearest = gap.argmin(axis=1)
            mutual = gap.argmin(axis=0)[nearest] == index
            matched = (gap[index, nearest] < (reach or 0.09)) & mutual
            if not reach or not matched.any():
                break
            error = self.cones[nearest[matched]] - world[matched]
            arm = world[matched] - pose[:2]
            # 미지수 (dx, dy, dheading). 예상 위치에서 크게 벗어나지 않도록 약하게 묶음
            a = np.zeros((2 * len(arm) + 3, 3))
            b = np.zeros(2 * len(arm) + 3)
            a[0:-3:2, 0] = a[1:-3:2, 1] = 1
            a[0:-3:2, 2], a[1:-3:2, 2] = -arm[:, 1], arm[:, 0]
            b[0:-3:2], b[1:-3:2] = error[:, 0], error[:, 1]
            hold = np.array(HOLD)
            a[-3:] = np.diag(hold)
            b[-3:] = hold * (guess - pose)
            pose = pose + np.linalg.solve(a.T @ a, a.T @ b)
        score = float((1 - gap[index, nearest][matched] / 0.09).sum()) - 4.0 * shift
        return score, pose, matched, nearest

    # ------------------------------------------------------------------ 경로
    def _clearance(self, states, obstacles, radius):
        """각 상태(x, y, heading)에서 차체와 가장 가까운 장애물 사이 여유."""
        if not len(obstacles):
            return np.full(len(states), 1.0)
        dx = obstacles[None, :, 0] - states[:, 0:1]
        dy = obstacles[None, :, 1] - states[:, 1:2]
        c, s = np.cos(states[:, 2:3]), np.sin(states[:, 2:3])
        ahead = np.abs(c * dx + s * dy - (FRONT + REAR) / 2) - (FRONT - REAR) / 2
        side = np.abs(-s * dx + c * dy) - HALF_WIDTH
        outside = np.hypot(np.maximum(ahead, 0), np.maximum(side, 0)) + np.minimum(np.maximum(ahead, side), 0)
        return (outside - radius).min(axis=1)

    def plan(self):
        """앞으로 갈 길을 정함. 원호를 이어 붙인 후보를 넓혀 가며 비용이 낮은 것만 남김."""
        if self.pose[0] + FRONT < self.gate[0] - 0.1 and self.pose[1] < LANE_Y + 0.1:
            self._make_fence()              # 입구에 닿기 전까지는 더 잘 보이는 대로 고침
        seen = self.cones[self.counts >= 3]
        seen = seen[np.hypot(*(seen - self.start[:2]).T) < 2.1]
        pairs = np.hypot(*(seen[:, None] - seen[None]).transpose(2, 0, 1)) if len(seen) else np.empty((0, 0))
        i, j = np.nonzero(np.triu(pairs < 0.42, 1))         # 이웃한 라바콘 사이로는 빠져나가지 않음
        fence = self.fence[np.hypot(*(self.fence - self.start[:2]).T) < 2.0]
        fence = np.vstack((fence, (seen[i] + seen[j]) / 2))
        limit = self.max_curvature * self.turn_gain
        curvatures = np.linspace(-1, 1, BENDS) * limit
        states = self.start[None].copy()
        cost = np.zeros(1)
        bend = np.full(1, np.nan)
        worst = np.ones(1)
        history = [states]
        bends = []
        parents = []
        for depth in range(DEPTH):
            n = len(states)
            k = np.tile(curvatures, n)
            parent = np.repeat(np.arange(n), len(curvatures))
            base = states[parent]
            turn = k * STEP
            middle = base[:, 2] + turn / 2
            new = np.column_stack((base[:, 0] + STEP * np.cos(middle), base[:, 1] + STEP * np.sin(middle), base[:, 2] + turn))
            gap = self._clearance(new, seen, CONE_RADIUS)
            wall = self._clearance(new, fence, 0.0)
            # 바깥 선: 차체가 10 cm 넘게 나가지 않도록 앞뒤 모서리로 확인
            c, s = np.cos(new[:, 2]), np.sin(new[:, 2])
            edge = np.full(len(new), np.inf)
            for ahead in (FRONT, REAR):
                for side in (-HALF_WIDTH, HALF_WIDTH):
                    edge = np.minimum(edge, track_left(new[:, 0] + c * ahead - s * side, new[:, 1] + s * ahead + c * side))
            edge = edge + LANE_WIDTH / 2 + 0.10
            step_cost = TIGHT * np.exp(np.clip(-gap / SOFT, -20, 6))
            step_cost += 3.0 * np.maximum(0, 0.03 - wall) / 0.03 + FENCE * (wall < 0)
            step_cost += 3.0 * np.maximum(0, 0.08 - edge) / 0.08 + 60.0 * (edge < 0)
            change = np.where(np.isnan(bend[parent]), 0.0, np.abs(k - bend[parent]) / limit)
            step_cost += 0.5 * change ** 2 + 0.15 * (k / limit) ** 2
            # 출구 뒤 차로에 가까우면 차로 방향으로
            lane_left = track_left(new[:, 0], new[:, 1])
            out = (new[:, 0] > self.gate[0] + 0.6) & (lane_left < 0.45)
            off = np.abs(wrap(new[:, 2] - track_heading(new[:, 0], new[:, 1])))
            step_cost += np.where(out, 1.5 * off + 8.0 * np.maximum(off - 1.2, 0) + 3.0 * np.abs(lane_left), 0.0)
            total = cost[parent] + step_cost
            # 비슷한 상태는 하나만 남겨 여러 갈래를 유지
            keys = np.round(new / KEY).astype(int)
            order = np.argsort(total)
            _, first = np.unique(keys[order], axis=0, return_index=True)
            keep = order[np.sort(first)][:BEAM]
            parents.append(parent[keep])
            states, cost, bend = new[keep], total[keep], k[keep]
            worst = np.minimum(worst[parent[keep]], gap[keep])
            history.append(states)
            bends.append(bend)
        index = int(np.argmin(cost))
        self.clearance = float(worst[index])
        path, used = [], []
        for depth in range(DEPTH, 0, -1):
            path.append(history[depth][index])
            used.append(bends[depth - 1][index])
            index = parents[depth - 1][index]
        path = np.array([self.start, *path[::-1]])
        self.path = path
        self.bends = np.array(used[::-1])
        blocked = np.minimum(self._clearance(path, seen, CONE_RADIUS) + 0.03, self._clearance(path, fence, 0.0) + 0.05) < 0
        self.free_length = STEP * float(np.argmax(blocked) if blocked.any() else DEPTH)

    def wheel_angle(self):
        """고른 길의 굽은 정도를 그대로 쓰고, 길에서 벗어난 만큼만 더 꺾음. 반환: 앞바퀴 각도(rad, 왼쪽 +)."""
        d = self.start[:2] - self.path[:, :2]
        ahead = d[:, 0] * np.cos(self.path[:, 2]) + d[:, 1] * np.sin(self.path[:, 2])
        i = int(np.clip(np.argmax(ahead < 0) - 1 if (ahead < 0).any() else len(ahead) - 1, 0, len(self.bends) - 1))
        along = float(np.clip(ahead[i], 0.0, STEP))
        k = self.bends[i]
        x, y, heading = self.path[i]
        middle = heading + k * along / 2
        x, y, heading = x + along * math.cos(middle), y + along * math.sin(middle), heading + k * along
        side = -math.sin(heading) * (self.start[0] - x) + math.cos(heading) * (self.start[1] - y)
        k -= TRACK_SIDE * side + TRACK_TURN * float(wrap(self.start[2] - heading))
        return math.atan(self.wheelbase * k / self.turn_gain)

    # ------------------------------------------------------------------ 차로 복귀
    def expected_lane(self):
        """지금 위치에서 보여야 할 차로 (lane.py 형식). 차로로 돌아올 때가 아니면 None."""
        x = self.pose[0] + math.cos(self.pose[2]) * self.camera_ahead
        y = self.pose[1] + math.sin(self.pose[2]) * self.camera_ahead
        if x < HALF_X + RADIUS - 0.7 or y < -HALF_Y or abs(float(track_left(x, y))) > 0.5:
            return None
        ahead_x, ahead_y = x + math.cos(self.pose[2]) * X_REF, y + math.sin(self.pose[2]) * X_REF
        heading = float(wrap(track_heading(ahead_x, ahead_y) - self.pose[2]))
        if abs(heading) > 0.9:
            return None
        offset = -float(track_left(ahead_x, ahead_y)) / math.cos(heading)
        curvature = 1 / RADIUS if abs(ahead_x) > HALF_X and abs(ahead_y) > HALF_Y else 0.0
        return np.array([offset, heading, curvature])
