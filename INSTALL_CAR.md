# 차량 설치 안내 (차량의 Claude가 읽고 실행하는 문서)

이 문서는 차량(Jetson Orin NX, Ubuntu 22.04, ROS 2 Humble) 안에서 실행 중인 Claude Code를 위한 것입니다.
사용자가 이 문서대로 설치해 달라고 하면 아래 순서로 진행하세요. 사용자에게는 한국어로 쉽게 설명하세요.

## 반드시 지킬 것

1. **차를 움직이는 명령은 직접 실행하지 않습니다.** `orda.sh drive`, `orda.sh key`, `/motor` 토픽 발행은 사용자가 직접 합니다. Claude는 `install`, `check`, `preview`까지만 실행합니다.
2. 기존 `~/hanyang_finals` 폴더를 지우지 않습니다. `install`이 `~/hanyang_finals_backup_날짜`로 이름을 바꿔 보관합니다.
3. 네트워크 설정(유선 IP, Wi-Fi, 핫스팟)을 바꾸지 않습니다. 원격 접속이 끊길 수 있습니다.
4. 주행 코드의 동작을 바꾸거나 GitHub에 push하지 않습니다. 오류가 나면 원인과 오류 원문을 사용자에게 보여 주고 물어봅니다.
5. `sudo`가 필요하면 이유를 설명하고 사용자가 직접 실행하게 합니다.
6. 계속 실행되는 명령은 아래처럼 `timeout -s INT`를 붙여 스스로 끝나게 합니다.

## 1단계. 상태 확인

```bash
lsb_release -ds; uname -m; ls /opt/ros
ls -d ~/hanyang_finals ~/ros2_ws ~/ORDA_main 2>/dev/null
ls -l /dev/video* /dev/ttyUSB* /dev/arduino
groups
df -h ~ | tail -1
pgrep -af "track_drive|motor_serial|sllidar|hanyang_finals"
```

- 정상: ROS `humble`, `~/ros2_ws`(라이다 드라이버) 있음, `/dev/video0`, `/dev/ttyUSB0`, `/dev/arduino` 있음, `groups`에 `dialout` 있음.
- 이미 실행 중인 주행·센서 프로그램이 있으면 임의로 끄지 말고 사용자에게 알립니다.
- 장치가 없으면 케이블을 확인해 달라고 합니다. 번호만 다르면(예: `/dev/video2`) 뒤의 명령 앞에 `CAMERA=/dev/video2`처럼 붙입니다 (`LIDAR=`, `MOTOR=`도 같음).

## 2단계. 코드 받기

이 문서를 `~/ORDA_main` 안에서 읽고 있다면 이미 받은 것이므로 `git -C ~/ORDA_main pull`만 합니다.

```bash
git clone -b lane-driving https://github.com/jjongta03/ORDA_main.git ~/ORDA_main
```

인터넷이 안 되면 사용자에게 다음을 요청합니다: 노트북에서
<https://github.com/jjongta03/ORDA_main/archive/refs/heads/lane-driving.zip> 을 받아 USB로 옮기기.
압축을 풀면 나오는 `ORDA_main-lane-driving` 폴더를 `~/ORDA_main`으로 옮기면 이후는 같습니다.

## 3단계. 설치

```bash
bash ~/ORDA_main/hanyang_finals/orda.sh install
```

`설치 완료`가 나오고 아래 명령에 `drive`, `motor_serial`, `start_key`가 보이면 성공입니다.

```bash
source /opt/ros/humble/setup.bash; source ~/hanyang_finals/install/setup.bash; ros2 pkg executables hanyang_finals
```

백업된 폴더의 `driving.py`에 팀이 직접 작성한 내용이 있었는지 확인해(`compute_command`가 `'todo'`만 반환하면 원본) 사용자에게 알려 줍니다.

## 4단계. 센서 확인 (차는 움직이지 않음)

```bash
timeout -s INT 20 bash ~/hanyang_finals/orda.sh check
```

장치 3개가 모두 `정상`이고 `Could not open`, `Arduino serial error`, `LiDAR failed`가 없으면 됩니다.
`no reply was received`는 이 차에서 정상입니다. 화면 창이 안 뜨는 오류는 원격 화면 문제이므로 다음 단계로 진행해도 됩니다.

## 5단계. 판단 확인과 젯슨 속도 측정 (모터로 아무것도 보내지 않음)

차를 **카메라에 차선이 보이게 차로 위에** 놓아 달라고 사용자에게 먼저 요청합니다.

```bash
timeout -s INT 25 bash ~/hanyang_finals/orda.sh preview > /tmp/orda_preview.log 2>&1; grep -E "ready|lane|waiting|error" /tmp/orda_preview.log | sort | uniq -c | sort -rn | head -20
```

출력 예: `preview ready (steer would be 89, light=red checker=0.45m 9 ms) | steer=90 speed=90`

| 나온 값 | 뜻과 할 일 |
|---|---|
| `steer would be` 90 근처 | 직선 차로에서 정상. 사용자가 차를 밀어 왼쪽 코너를 보게 했을 때 90보다 작아져야 함 |
| `ms`가 25 이하 | 젯슨 속도 충분 |
| `ms`가 25~50 | 달릴 수는 있으나 사용자에게 알림. `nvpmodel -q`로 전원 모드를 확인해 함께 보고 |
| `ms`가 50 이상 | 카메라(20 Hz)를 따라가지 못함. **주행하지 말고** 사용자에게 알림 |
| `light=` `red`/`green`/`-` | 보이는 신호등 색(주황불이나 안 보이면 `-`). 신호등 앞에 차를 두고 색을 바꿔 가며 맞는지 확인 |
| `checker=0.45m` | 카메라에서 체커보드까지 거리. 자로 잰 값과 5 cm 넘게 다르면 사용자에게 알림 |
| `cone=camera` `cone=lidar` `cone=camera+lidar` | 안쪽(왼쪽) 선 옆 라바콘을 찾은 센서. 아래 "라바콘 확인" 참고 |
| `lane_check conf=0.35` | 차선이 아직 확실하지 않아 출발하지 않는 상태. 차로 위에서도 계속 나오면 `conf` 값과 카메라 화면을 사용자에게 보여 줌 |
| `lane_lost`가 계속 | 카메라에 차선이 안 보이거나 카메라 각도가 바뀜. 카메라 화면을 확인 |
| `waiting_camera`, `waiting_lidar`가 계속 | 해당 센서 입력 없음. 로그에서 오류 확인 |

시작 직후 몇 줄의 `waiting_*`는 정상입니다.

### 라바콘 확인 (preview를 켠 채로)

사용자에게 라바콘 하나를 아래 위치에 차례로 놓아 달라고 하고 `cone=` 값을 기록합니다.

| 라바콘 위치 | 정상 |
|---|---|
| 없음 | `cone=`이 나오지 않음 |
| 차 앞 50 cm~1 m, 왼쪽 선 바로 바깥 | `camera+lidar` |
| 차 왼쪽 바로 옆, 차에서 15 cm | `lidar` |
| 차 오른쪽 옆 | 나오지 않음 (나오면 좌우가 반대이니 주행하지 말고 사용자에게 알림) |

### 라바콘 길 확인 (preview를 켠 채로)

차를 **체커보드 앞 약 10 cm, 차로 가운데에서 오른쪽으로 7 cm**에 놓고, 초록 라바콘 길과 차로를 막는 빨간 라바콘을 대회처럼 배치해 달라고 합니다.

| 배치 | 정상 |
|---|---|
| 빨간 라바콘이 차로를 막음 | `ahead=cone`이 계속 나오고 `cones=`가 앞쪽 라바콘 수와 비슷함 (멀거나 가려진 것은 빠질 수 있음) |
| 빨간 라바콘을 치움 | `ahead=cone`이 나오지 않음 |

빨간 라바콘을 치웠는데도 `ahead=cone`이 나오거나, 막았는데 나오지 않으면 주행하지 말고 사용자에게 알립니다.
라이다 원본을 함께 남기면 분석할 수 있습니다: `timeout -s INT 15 bash ~/hanyang_finals/orda.sh record`

주행 중 상태에 `waiting_camera`가 나오면 카메라 영상이 0.4초 넘게 끊긴 것입니다. 반복되면 빨간불을 놓칠 수 있으니 사용자에게 알립니다.
`ros2 topic hz /camera/image_raw`가 15 이상이면 정상입니다.

## 6단계. 사용자에게 보고

아래를 짧게 정리해 알려 주고 멈춥니다.

- 설치 성공 여부와 백업 폴더 이름
- 장치 3개의 상태
- `steer would be` 값의 범위와 `ms` 최댓값
- 라바콘 위치별 `cone=` 값
- 해결하지 못한 오류의 원문

그다음 사용자가 직접 할 일을 안내합니다.

1. 차를 받침판에 올려 **바퀴를 띄웁니다.**
2. 터미널 1: `bash ~/hanyang_finals/orda.sh drive`
3. 터미널 2: `bash ~/hanyang_finals/orda.sh key` → 엔터로 출발, 스페이스바로 정지
4. 정지가 잘 되는지 확인한 뒤 트랙 직선에 내려놓고 달립니다. 한 명이 옆에서 차를 잡을 준비를 합니다.
5. 녹화(터미널 3): `bash ~/hanyang_finals/orda.sh record`

1랩은 안쪽 선을 차 밑에 두고 달리고(`mode=line`), 라바콘 옆에서는 잠깐 중앙으로 피합니다. 빨간불에 체커보드에 도착하면 차로 중앙 주행(`mode=center`)으로 바뀝니다. 모두 자동이며 바꾸는 키는 없습니다. 빨간불이면 체커보드 앞에서 멈추고 초록불에 다시 출발합니다. 체커보드 뒤 차로가 라바콘으로 막혀 있으면 초록 라바콘 사이로 들어갑니다. 방해차량은 **아직 피하거나 멈추지 않습니다.** 속도(`drive_speed`)는 99로 둡니다.

## 이미 설치한 차를 업데이트할 때

```bash
git -C ~/ORDA_main pull && bash ~/ORDA_main/hanyang_finals/orda.sh install
```

`install`은 `~/hanyang_finals/config/drive.yaml`에 저장된 값을 새 설정으로 자동으로 옮기고, 유지한 값을 화면에 보여 줍니다.

- **`pull` 전에** 현재 값과 직접 고친 코드가 있는지 확인해 사용자에게 보여 줍니다.
  ```bash
  cat ~/hanyang_finals/config/drive.yaml; git -C ~/ORDA_main status -s
  diff -r -x build -x install -x log -x __pycache__ -x .git ~/ORDA_main/hanyang_finals ~/hanyang_finals
  ```
  - 차이가 `drive.yaml`의 숫자뿐이면 그대로 진행합니다.
  - `.py` 파일도 고쳐져 있으면 진행하지 말고 차이를 사용자에게 보여 줍니다.
  - 조정한 값이 `~/ORDA_main` 쪽 `drive.yaml`에만 저장돼 있으면, 그 값을 `~/hanyang_finals/config/drive.yaml`에 먼저 옮긴 뒤 `git -C ~/ORDA_main checkout -- hanyang_finals/config/drive.yaml`을 실행하고 진행합니다.
- 예전 설정 `inner_line_m`은 `line_trace_m`으로 바뀌었습니다. 설치할 때 `옮기지 않은 항목: inner_line_m`이 나오는 것은 정상이며, 새 기본값 0.15(라인트레이싱 켜짐)를 씁니다.
- **설치 후** `grep -E "steer_per_deg|steer_center" ~/hanyang_finals/config/drive.yaml`로 값이 그대로인지 확인합니다.
- 예전의 수동주행 파일(`keyboard.py`, `manual_drive.sh`)은 쓰지 않기로 했으므로 되살리지 않습니다. 백업 폴더는 그대로 둡니다.
- 설치 후 4~6단계를 다시 합니다.

## 주행 후: 정지 위치 조정

빨간불에서 멈춘 차의 앞 끝과 체커보드 사이를 자로 잽니다. 차 앞뒤가 모두 체커보드와 흰 선 사이에 들어와야 합니다.
목표는 약 11 cm입니다. `drive.yaml`의 `stop_gap_m`을 (11 - 잰 값) cm만큼 늘립니다.
예: 5 cm 앞에 섰으면 `0.11` → `0.17`. 18 cm 앞에 섰으면 `0.11` → `0.04`. 고친 뒤 `drive`를 다시 시작합니다.

## 주행 후: 조정한 값 저장

`key` 창의 `+ - [ ]`로 바꾼 값은 프로그램을 끄면 사라집니다. 사용자가 "지금 값으로 저장해 줘"라고 하면:

1. 사용자에게 `drive` 터미널에 마지막으로 나온 `steer_per_deg`, `steer_center` 값을 묻습니다.
   또는 로그에서 찾습니다: `grep -rhoE "\[[0-9.]+\] \[track_drive\]: 조향 조정.*" ~/.ros/log | sort | tail -1`
2. `~/hanyang_finals/config/drive.yaml`에서 그 줄들의 숫자만 바꿉니다. 소수점은 유지합니다(`90.0`을 `90`으로 쓰면 오류).
3. 바꾼 내용을 보여 주고, `drive`를 다시 시작하면 적용된다고 알려 줍니다. 다시 빌드할 필요는 없습니다.

나중에 `install`을 다시 해도 이 값은 유지됩니다.
