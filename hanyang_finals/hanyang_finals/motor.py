"""Arduino motor bridge and neutral-only motor check for the scale car.

/motor (std_msgs/Int16MultiArray) [steer, speed]
  steer: 45 full left, 90 straight, 135 full right
  speed: 90 neutral, 98-119 forward (larger is faster)
The bridge sends neutral when commands stop for 0.25 s or are out of range.
"""

import argparse
import math
import signal
import time

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Int16MultiArray


NEUTRAL = (90, 90)
ARDUINO_PORT = '/dev/arduino'
ARDUINO_STARTUP_S = 4.0
ARDUINO_READY = b'=== Simple RC Servo Serial Receiver ==='
MOTOR_PERIOD_S = 1.0 / 30
MAX_STEER_STEP = 15  # 대회 규정: 명령 1회당 조향 변화 최대 15 (서보모터 보호)


def motor_packet(steer, speed):
    fields = (3, steer, speed, 0, 0)
    return bytes((0xEA, *fields, (-sum(fields)) & 0xFF, 0x03))


def limit_steer(previous, target):
    return max(previous - MAX_STEER_STEP, min(previous + MAX_STEER_STEP, target))


def open_arduino(port):
    import serial

    return serial.Serial(port, 115200, timeout=0, write_timeout=0.1, exclusive=True)


def wait_for_arduino(arduino):
    # Bytes sent during reset can be picked up by the AVR bootloader.
    deadline = time.monotonic() + ARDUINO_STARTUP_S
    received = bytearray()
    while time.monotonic() < deadline:
        received.extend(arduino.read(1024))
        if ARDUINO_READY in received:
            return
        if len(received) > 4096:
            del received[:-1024]
        time.sleep(MOTOR_PERIOD_S)


def write_motor_command(arduino, command):
    packet = motor_packet(*command)
    if arduino.write(packet) != len(packet):
        raise OSError('Incomplete Arduino command write')


class MotorSerial(Node):
    def __init__(self):
        super().__init__('track_motor_serial')
        port = self.declare_parameter('port', ARDUINO_PORT, ParameterDescriptor(read_only=True)).value
        self.serial = open_arduino(port)
        try:
            wait_for_arduino(self.serial)
        except BaseException:
            self.serial.close()
            raise
        self.command = NEUTRAL
        self.command_at = -math.inf
        self.steer = NEUTRAL[0]     # 마지막으로 보낸 조향값
        self.create_subscription(Int16MultiArray, 'motor_topic', self.on_command, 1)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(MOTOR_PERIOD_S, self.send_command, clock=self.steady_clock)
        self.get_logger().info(f'Arduino connected on {port} (115200 baud)')

    def on_command(self, message):
        self.command = NEUTRAL
        if len(message.data) >= 2:
            steer, speed = message.data[:2]
            if 45 <= steer <= 135 and 90 <= speed <= 119:
                self.command = (steer, speed)
        self.command_at = time.monotonic()

    def send_command(self):
        now = time.monotonic()
        command = self.command if now - self.command_at <= 0.25 else NEUTRAL
        self.write_limited(command)
        self.serial.read(1024)  # Drain the firmware's startup and per-command debug lines.

    def write_limited(self, command):
        steer = limit_steer(self.steer, command[0])
        write_motor_command(self.serial, (steer, command[1]))
        self.steer = steer

    def stop(self):
        try:
            # 구동은 바로 멈추고 조향만 나눠서 중앙으로 되돌림
            self.write_limited(NEUTRAL)
            while self.steer != NEUTRAL[0]:
                time.sleep(MOTOR_PERIOD_S)
                self.write_limited(NEUTRAL)
        except OSError as exc:
            self.get_logger().error(f'Failed to send neutral to Arduino: {exc}')
        finally:
            self.serial.close()


def spin_node(node_type, args):
    stopping = False

    def interrupt(_signum, _frame):
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    previous_sigint = signal.signal(signal.SIGINT, interrupt)
    previous_sigterm = signal.signal(signal.SIGTERM, interrupt)
    executor = SingleThreadedExecutor()
    node = None
    try:
        node = node_type()
        executor.add_node(node)
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    finally:
        try:
            if node is not None:
                try:
                    node.stop()
                finally:
                    executor.remove_node(node)
                    node.destroy_node()
        finally:
            executor.shutdown()
            rclpy.try_shutdown()
            signal.signal(signal.SIGINT, previous_sigint)
            signal.signal(signal.SIGTERM, previous_sigterm)


def motor_main(args=None):
    spin_node(MotorSerial, args)


def motor_check_main(args=None):
    """Send only neutral (steer 90, speed 90) and report the Arduino reply if any. The car never moves."""
    parser = argparse.ArgumentParser(description='Send neutral (steer=90 speed=90) only; the car does not move.')
    parser.add_argument('--port', default=ARDUINO_PORT, help='Arduino serial device, default /dev/arduino')
    parser.add_argument('--seconds', type=float, default=3.0, help='How long to send neutral, default 3 seconds')
    options = parser.parse_args(args)
    if not math.isfinite(options.seconds) or options.seconds <= 0:
        parser.error('--seconds must be positive and finite')

    expected = b'[CMD] steer=90, speed=90'

    def hold_neutral(arduino, seconds):
        deadline = time.monotonic() + seconds
        replies = bytearray()
        acknowledged = False
        while time.monotonic() < deadline:
            write_motor_command(arduino, NEUTRAL)
            replies.extend(arduino.read(1024))
            acknowledged |= expected in replies
            if len(replies) > 4096:
                del replies[:-1024]
            time.sleep(max(0.0, min(MOTOR_PERIOD_S, deadline - time.monotonic())))
        replies.extend(arduino.read(1024))
        return acknowledged or expected in replies, replies

    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    previous_sigterm = signal.signal(signal.SIGTERM, interrupt)
    try:
        with open_arduino(options.port) as arduino:
            print(f'Waiting for Arduino startup on {options.port}.', flush=True)
            wait_for_arduino(arduino)
            try:
                print(f'Sending neutral (steer=90 speed=90) for {options.seconds:g} seconds.', flush=True)
                ok, replies = hold_neutral(arduino, options.seconds)
                if ok:
                    print('Arduino OK: confirmed steer=90 speed=90 (stopped).', flush=True)
                else:
                    # This car's Arduino/CH340 may not send replies back; the drive bridge never needs them.
                    print(f'Neutral sent on {options.port}, but no reply was received '
                          f'(the motor bridge does not need replies).', flush=True)
            finally:
                write_motor_command(arduino, NEUTRAL)
    except KeyboardInterrupt:
        pass
    except OSError as exc:
        parser.exit(1, f'Arduino serial error: {exc}\n')
    finally:
        signal.signal(signal.SIGTERM, previous_sigterm)
