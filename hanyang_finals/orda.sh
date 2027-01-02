#!/bin/bash
# 차량에서 쓰는 짧은 명령 모음. 사용: bash orda.sh install | check | preview | drive | key | record
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAR="$HOME/hanyang_finals"
CAMERA="${CAMERA:-/dev/video0}"
LIDAR="${LIDAR:-/dev/ttyUSB0}"
MOTOR="${MOTOR:-/dev/arduino}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1  # 계산 스레드가 CPU를 다 차지해 차선 인식이 느려지는 것을 막음

# 차에서 맞춰 저장한 drive.yaml 값을 새 drive.yaml로 옮김. 새로 생긴 항목은 새 기본값을 씀
keep_settings() {
  python3 - "$1" "$2" <<'PY'
import re
import sys

LINE = re.compile(r'^(\s+)(\w+):([ \t]+)([^\s#]+)(.*)$')
old_path, new_path = sys.argv[1:]
with open(old_path, encoding='utf-8') as file:
    old = {m[2]: m[4] for m in map(LINE.match, file.read().splitlines()) if m}
lines, kept = [], []
with open(new_path, encoding='utf-8') as file:
    for line in file.read().splitlines():
        m = LINE.match(line)
        if m:
            value = old.pop(m[2], m[4])
            if re.fullmatch(r'-?\d+', value) and re.fullmatch(r'-?\d+\.\d+', m[4]):
                value += '.0'       # 소수 항목에 정수를 쓰면 실행 오류가 남
            if value != m[4]:
                kept.append(f'  {m[2]}: {value}  (새 기본값 {m[4]})')
                line = f'{m[1]}{m[2]}:{m[3]}{value}{m[5]}'
        lines.append(line)
with open(new_path, 'w', encoding='utf-8') as file:
    file.write('\n'.join(lines) + '\n')
print('\n'.join(['차에서 맞춘 값을 그대로 유지했습니다.', *kept]) if kept else '기본값과 다른 설정은 없었습니다.')
if old:
    print('새 코드에 없어 옮기지 않은 항목:', ', '.join(old))
PY
}

source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash" || exit 1
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"

if [ "$1" = install ]; then
  if [ "$HERE" != "$CAR" ]; then
    if [ -e "$CAR" ]; then
      BACKUP="${CAR}_backup_$(date +%m%d_%H%M%S)"
      mv "$CAR" "$BACKUP" || exit 1
      echo "기존 폴더는 $BACKUP 에 보관했습니다."
    fi
    cp -r "$HERE" "$CAR" || exit 1
    if [ -n "$BACKUP" ] && [ -f "$BACKUP/config/drive.yaml" ]; then
      keep_settings "$BACKUP/config/drive.yaml" "$CAR/config/drive.yaml" ||
        { echo "설정을 옮기지 못했습니다. $BACKUP/config/drive.yaml 을 확인하세요."; exit 1; }
    fi
  fi
  cd "$CAR" && colcon build --symlink-install && echo "설치 완료. 다음: bash ~/hanyang_finals/orda.sh check"
  exit
fi

source "$CAR/install/setup.bash" || { echo "먼저 설치하세요: bash orda.sh install"; exit 1; }
DRIVE=(ros2 launch hanyang_finals drive.launch.py camera_device:="$CAMERA" lidar_port:="$LIDAR" motor_port:="$MOTOR")

case "$1" in
  check)
    for device in "$CAMERA" "$LIDAR" "$MOTOR"; do
      [ -e "$device" ] && echo "정상  $device" || echo "없음  $device  <- 연결을 확인하세요"
    done
    exec ros2 launch hanyang_finals vehicle_test.launch.py camera_device:="$CAMERA" lidar_port:="$LIDAR" motor_port:="$MOTOR" ;;
  preview)
    # 모터로는 아무것도 보내지 않고 판단만 화면에 출력
    "${DRIVE[@]}" enable_motion:=false &
    PID=$!
    trap 'kill -INT $PID 2>/dev/null' INT TERM
    ros2 topic echo --field data /hanyang_finals/status std_msgs/msg/String
    kill -INT $PID 2>/dev/null
    wait $PID ;;
  drive) exec "${DRIVE[@]}" ;;
  key) exec ros2 run hanyang_finals start_key ;;
  record)
    mkdir -p "$HOME/bags"
    exec ros2 bag record -o "$HOME/bags/run_$(date +%m%d_%H%M%S)" /camera/image_raw /scan /motor /hanyang_finals/status ;;
  *) echo "사용: bash orda.sh install | check | preview | drive | key | record" ;;
esac
