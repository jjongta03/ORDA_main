# hanyang_finals — 본선 참가자 패키지

패키지 위치: `/home/huins/hanyang_finals`
주행 판단 파일: `/home/huins/hanyang_finals/hanyang_finals/driving.py`의 `compute_command()`

---

## 짧은 명령 (차량에서 이것만 써도 됩니다)

```bash
git clone -b lane-driving https://github.com/jjongta03/ORDA_main.git ~/ORDA_main
bash ~/ORDA_main/hanyang_finals/orda.sh install
```
→ 기존 `~/hanyang_finals`는 이름을 바꿔 보관하고 새 코드를 설치합니다. 이후 업데이트는 `git -C ~/ORDA_main pull` 다음에 `install`을 다시 실행합니다. 차에서 맞춰 `drive.yaml`에 저장한 값은 그대로 유지됩니다.

| 명령 | 하는 일 |
|---|---|
| `bash ~/hanyang_finals/orda.sh check` | 카메라·라이다 화면과 모터 연결 확인 (차는 움직이지 않음) |
| `bash ~/hanyang_finals/orda.sh preview` | 모터 없이 차선 판단만 확인 |
| `bash ~/hanyang_finals/orda.sh drive` | 실제 주행 준비 |
| `bash ~/hanyang_finals/orda.sh key` | 출발·정지·조향 조정 키 (다른 터미널) |
| `bash ~/hanyang_finals/orda.sh record` | `~/bags`에 녹화 (다른 터미널) |

장치 경로가 다르면 앞에 붙입니다. 예: `CAMERA=/dev/video2 bash ~/hanyang_finals/orda.sh drive`

아래는 같은 일을 직접 하는 방법입니다.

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
→ 실제 주행. 차선을 찾으면 `ready` 상태로 기다리고, 아래 키를 눌러야 출발합니다. 종료는 `Ctrl+C` (종료 시 중립을 보냄).

```bash
ros2 run hanyang_finals start_key
```
→ (다른 터미널) 엔터를 누르면 출발, 스페이스바나 `q`는 정지. `+ - [ ]`는 조향 조정(아래 "조향 맞추기"). 이 창을 닫아도 차는 멈추지 않습니다.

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

## 조향 맞추기 (재지 않고 달리면서)

연습 주행 중 `start_key` 창에서 차를 보며 누릅니다. 바로 적용됩니다.

| 차의 모습 | 누를 키 |
|---|---|
| 코너에서 바깥쪽으로 밀림 | `+` |
| 코너에서 안쪽 선을 밟음 | `-` |
| 직선에서 왼쪽으로 치우침 | `]` |
| 직선에서 오른쪽으로 치우침 | `[` |

직선을 먼저 맞추고 코너를 맞춥니다. 한 번에 2~3번만 누르고 다시 지켜보세요.
주행 창에 나오는 `steer_per_deg`와 `steer_center` 값을 `config/drive.yaml`에 적어야 다음 실행에도 유지됩니다.

## 1랩 라인트레이싱과 중앙 주행 (자동 전환)

출발하면 1랩은 안쪽(왼쪽) 선을 차 밑에 두고 달리고, 상황에 따라 스스로 바뀝니다. 상태의 `mode=`로 확인합니다.

| 상황 | 달리는 위치 | 상태 |
|---|---|---|
| 1랩 | 안쪽 선을 따라감 (`line_trace_m`, 기본 0.15) | `mode=line inner=0.15m` |
| 안쪽 선 옆에 라바콘이 있음 | 차로 중앙으로 갔다가, 지나치면 다시 선으로 | `mode=line cone=...` |
| 빨간불이 보임 | 차로 중앙 | `mode=line light=red` |
| 빨간불이 켜진 체커보드에 도착, 또는 한 바퀴를 돎 | 이때부터 계속 중앙 (2랩) | `mode=center` |

- 스페이스바로 세웠다가 엔터로 다시 출발하면 **1랩(라인트레이싱)부터** 시작합니다.
- `start_key` 창에서 `<`를 누르면 3 cm씩 중앙 쪽으로, `>`를 누르면 선 쪽으로 옮깁니다. 0은 중앙, 0.18은 선이 정확히 차 가운데입니다. 0에서는 라인트레이싱이 꺼집니다.
- 모의 주행에서 모든 바퀴가 선을 넘기까지 0.15는 5 cm 이상, 0.18은 2 cm 이상 남았습니다.
- 라바콘은 카메라와 라이다 중 하나라도 찾으면 피합니다. 상태에 `cone=camera`, `cone=lidar`, `cone=camera+lidar`로 나옵니다.
- 차 뒤쪽이 라바콘에 닿을 것 같으면 `drive.yaml`의 `cone_clear_s`와 `cone_hold_s`를 키웁니다.
- 라바콘이 없는데도 `cone=lidar`가 계속 나오면 라이다에 차의 전선 등이 걸린 것입니다. 전선을 정리하거나 `cone_lidar: false`로 끕니다.
- 맞춘 값은 `drive.yaml`의 `line_trace_m`에 적습니다.

## 빨간불 정지

빨간불이면 체커보드와 흰 선 사이에 서고(`red_stop`), 같은 자리에서 초록불이 켜지면 다시 출발합니다. 주황불에는 서지 않습니다.

- 멈췄을 때 차 앞 끝과 체커보드 사이가 약 11 cm면 알맞습니다. 너무 가까우면 `drive.yaml`의 `stop_gap_m`을 키우고, 멀면 줄입니다.
- 초록불인데 출발하지 않으면 스페이스바를 누른 뒤 엔터를 누릅니다.
- 끄려면 `red_stop: false`

## 라바콘 길 (라이다)

체커보드를 지난 뒤 **앞 차로가 라바콘으로 막혀 있으면** 초록 라바콘 사이 길로 들어갑니다(`cone_road`). 막혀 있지 않으면 계속 차로로 달립니다. 색은 보지 않고 라이다로만 판단합니다.

1. 체커보드 앞에서 차로와 체커보드로 차의 위치를 정하고, 라이다로 라바콘 지도를 만듭니다.
2. 달리면서 라바콘 위치로 차의 위치와 속도를 계산하고, 차 크기로 지나갈 수 있는 길을 스캔마다 다시 정합니다.
3. 길을 나와 카메라로 차선을 확인하면 차선 주행으로 돌아갑니다.

라바콘 배치는 외우지 않으므로 바뀌어도 됩니다. 길로 꺾을 자리를 만들려고 체커보드 앞에서는 오른쪽으로 7 cm 비켜 섭니다(`cone_side_m`).

| 상태 | 뜻 |
|---|---|
| `ready ... ahead=cone cones=12` | 체커보드 앞에서 막힌 차로를 확인함. `cones`는 찾은 라바콘 수 |
| `cone_road cones=15 gap=3cm wheel=25` | 라바콘 길 주행 중. `gap`은 받침까지 계산상 가장 좁은 여유, `wheel`은 추정한 최대 바퀴 각도 |
| `cone_blocked` | 범퍼 바로 앞이 막혀 정지. 비키면 다시 감 |

- 라바콘 길을 끝까지 달린 뒤 `wheel` 값이 `max_wheel_deg`와 2 이상 다르면 그 값으로 고칩니다(소수점 포함, 예: `23.0`).
- 안쪽 라바콘에 닿으면 `cone_side_m`을 0.02씩 키우고, 바깥 선을 많이 넘으면 줄입니다.
- 끄려면 `cone_road: false`

## 녹화로 차선 인식 시험 (PC, ROS 없이 가능)

```bash
python tools/replay_lane.py bags/<녹화폴더> 결과.mp4
```
→ `ORDA_main` 폴더에서 실행합니다. 초록 선은 차로 중앙, 파란 선은 찾은 차선입니다.

---

## 고칠 파일

| 파일 | 내용 |
|---|---|
| `/home/huins/hanyang_finals/hanyang_finals/driving.py` | `compute_command(image, scan)`: 주행 판단 |
| `/home/huins/hanyang_finals/hanyang_finals/lane.py` | 차선 인식, 조향 각도 계산, 카메라 보정값 |
| `/home/huins/hanyang_finals/hanyang_finals/signal_stop.py` | 신호등 색, 체커보드 거리, 빨간불 정지 판단 |
| `/home/huins/hanyang_finals/hanyang_finals/cone_road.py` | 라이다로 라바콘 찾기, 차 위치 계산, 라바콘 길 경로 |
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
- 차선이 5장 연속 확실할 때만(신뢰도 0.5 초과, `start_confidence`) `ready`가 되고 출발함. 그전에는 `lane_check`
- 차선을 0.5초 넘게 놓치면 중립
- 조향은 명령 1회당 최대 15까지만 변화 (`motor.py`)
- 단, 시리얼 케이블이 빠지면 Arduino가 마지막 명령을 유지하므로 PC로 멈출 수 없습니다.
