# hanyang_finals — 본선 참가자 패키지

패키지 위치: `/home/huins/hanyang_finals`
주행 알고리즘을 작성할 파일: `/home/huins/hanyang_finals/hanyang_finals/driving.py`의 `compute_command()`

---

## 1. 처음 한 번: 빌드

```bash
source /opt/ros/humble/setup.bash
source /home/huins/ros2_ws/install/setup.bash
cd /home/huins/hanyang_finals && colcon build --symlink-install
```
→ 라이다 드라이버(`ros2_ws`)를 먼저 불러온 뒤, 이 폴더에서 바로 빌드합니다 (`build/ install/ log/`가 이 폴더 안에 생김).
`--symlink-install`이라 `driving.py`, `drive.yaml`을 고쳐도 다시 빌드할 필요가 없습니다.

## 2. 새 터미널마다

```bash
source /opt/ros/humble/setup.bash
source /home/huins/ros2_ws/install/setup.bash
source /home/huins/hanyang_finals/install/setup.bash
```
→ 터미널을 열 때마다 이 세 줄을 먼저 붙여넣습니다.

## 3. 장치 확인

```bash
ls -l /dev/video* /dev/ttyUSB* /dev/arduino
```
→ 카메라 `/dev/video0`, 라이다 `/dev/ttyUSB0`, 모터 Arduino `/dev/arduino`가 보이면 정상입니다.

## 4. 차량 점검

```bash
ros2 launch hanyang_finals vehicle_test.launch.py
```
→ 카메라·라이다를 켜고 카메라 화면과 라이다 화면(`lidar_view`)을 띄웁니다.
모터에는 중립(steer 90, speed 90)만 보냅니다. 차는 움직이지 않습니다. 시리얼 포트가 안 열리면 `Arduino serial error`가 나옵니다. 응답이 안 와도(`no reply was received`) 주행에는 문제없습니다.
라이다 화면은 위에서 내려다본 그림입니다: 노란 화살표가 차량 정면(위쪽), 원 간격 1 m, 좌상단 `Front`는 전방 ±18° 안의 최소 거리. 차 앞에 손을 대서 점이 위쪽에 찍히는지 확인하세요.

```bash
ros2 topic hz /scan
```
→ (다른 터미널) 라이다 데이터가 들어오는지 확인합니다.

```bash
ros2 run hanyang_finals motor_check --port /dev/arduino
```
→ 센서 없이 Arduino 연결만 확인합니다 (중립만 보냄, 차는 움직이지 않음).

## 5. 주행

```bash
ros2 launch hanyang_finals drive.launch.py camera_device:=/dev/video0 lidar_port:=/dev/ttyUSB0 enable_motion:=false
```
→ 모터 없이 판단만 확인합니다 (`/motor`를 보내지 않음).

```bash
ros2 launch hanyang_finals drive.launch.py camera_device:=/dev/video0 lidar_port:=/dev/ttyUSB0
```
→ 실제 주행. 종료는 `Ctrl+C` (종료 시 중립을 보냄).

```bash
ros2 topic echo /hanyang_finals/status
```
→ (다른 터미널) 주행 노드 상태를 봅니다.

```bash
ros2 run hanyang_finals lidar_view
```
→ (다른 터미널) 주행 중에도 라이다 화면을 띄웁니다. 창에서 `q` 또는 `Esc`로 닫습니다.

장치 경로가 다르면 `camera_device:=/dev/video2`, `lidar_port:=/dev/ttyUSB1`, `motor_port:=/dev/ttyACM0`처럼 바꿔 넣습니다.

---

## 고칠 파일

| 파일 | 내용 |
|---|---|
| `/home/huins/hanyang_finals/hanyang_finals/driving.py` | `compute_command(image, scan)`에 주행 알고리즘 작성 |
| `/home/huins/hanyang_finals/config/drive.yaml` | 주행 파라미터 |

`compute_command(image, scan)`:
- `image`: 카메라 영상 (numpy BGR, 640x480)
- `scan`: `LaserScan`. `self.scan_points(scan)` → 차량 기준 `x`(앞 +), `y`(왼쪽 +), 미터
- 반환: `(steer, speed, state)`

새 파라미터는 `drive.yaml`에 넣고, `driving.py`의 `TrackDrive.__init__` 안 `defaults`에 같은 이름으로 추가합니다.

## 명령 값

- `steer`: 45 왼쪽 끝 / 90 직진 / 135 오른쪽 끝
- `speed`: 90 정지 / 98~119 전진 (클수록 빠름)

## 토픽

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | 전방 카메라 |
| `/scan` | `sensor_msgs/LaserScan` | 라이다 (0°가 차량 뒤쪽, 180°가 정면 → `lidar_front_deg: 180`) |
| `/motor` | `std_msgs/Int16MultiArray` | `[steer, speed]` |
| `/hanyang_finals/status` | `std_msgs/String` | 주행 노드 상태 |

## 안전 장치 (이미 들어 있음)

- 카메라 0.4초, 라이다 0.5초 넘게 끊기면 중립
- `compute_command()`에서 예외가 나면 중립
- 모터 명령이 0.25초 넘게 끊기면 중립
- 단, 시리얼 케이블이 빠지면 Arduino가 마지막 명령을 유지하므로 PC로 멈출 수 없습니다.
