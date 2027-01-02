"""키보드로 출발/정지하고, 연습 중에는 조향을 조정."""

import os
import select
import sys
import termios
import tty

import rclpy
from std_msgs.msg import Bool, String


STOP_KEYS = (' ', 'q', 'Q')
TUNE_KEYS = {
    '+': ('stronger', '코너에서 더 꺾음'), '=': ('stronger', '코너에서 더 꺾음'),
    '-': ('weaker', '코너에서 덜 꺾음'),
    '[': ('left', '직진을 왼쪽으로'), ']': ('right', '직진을 오른쪽으로'),
}
UNUSED_KEYS = '<>,.'        # 예전 조정 키. 눌러도 출발하지 않게 무시 (라인트레이싱은 자동)


def main(args=None):
    if not sys.stdin.isatty():
        print('터미널에서 직접 실행하세요: ros2 run hanyang_finals start_key')
        return 1
    rclpy.init(args=args)
    node = rclpy.create_node('start_key')
    publisher = node.create_publisher(Bool, '/hanyang_finals/start', 1)
    tuner = node.create_publisher(String, '/hanyang_finals/tune', 10)
    settings = termios.tcgetattr(sys.stdin)
    print('스페이스바·q: 정지 / + -: 코너에서 더·덜 꺾기 / [ ]: 직진을 왼쪽·오른쪽으로 / 그 밖의 키: 출발\n'
          'Ctrl+C: 이 창 닫기 (차는 멈추지 않음)', flush=True)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            if not select.select([sys.stdin], [], [], 0.05)[0]:
                continue
            # 빠르게 누른 키도 한꺼번에 읽어 밀리지 않게 하고, 정지는 항상 먼저 처리
            keys = os.read(sys.stdin.fileno(), 64).decode(errors='ignore')
            if any(key in STOP_KEYS for key in keys):
                keys = ' '
            if keys and publisher.get_subscription_count() == 0:
                print('주행 노드가 아직 연결되지 않았습니다. 다시 눌러 주세요.', flush=True)
                continue
            for key in keys:
                if key in TUNE_KEYS:
                    name, text = TUNE_KEYS[key]
                    tuner.publish(String(data=name))
                    print(text, flush=True)
                elif key in UNUSED_KEYS:
                    print('쓰지 않는 키입니다. 라인트레이싱과 중앙 주행은 자동으로 바뀝니다.', flush=True)
                else:
                    go = key not in STOP_KEYS
                    publisher.publish(Bool(data=go))
                    print('출발' if go else '정지', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
