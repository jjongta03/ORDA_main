#!/bin/bash
# 차량에서 쓰는 짧은 명령 모음. 사용: bash orda.sh install | check | preview | drive | key | record
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAR="$HOME/hanyang_finals"
CAMERA="${CAMERA:-/dev/video0}"
LIDAR="${LIDAR:-/dev/ttyUSB0}"
MOTOR="${MOTOR:-/dev/arduino}"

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
