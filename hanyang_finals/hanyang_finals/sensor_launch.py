from pathlib import Path
import signal

from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.events import Shutdown, matches_action
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def sensor_arguments():
    return [
        DeclareLaunchArgument('camera_device', default_value='',
                              description='USB camera device, e.g. /dev/video0'),
        DeclareLaunchArgument('lidar_port', default_value='',
                              description='RPLIDAR A1 serial port, e.g. /dev/ttyUSB0'),
    ]


def device_path(value):
    if not value:
        return None
    path = Path(value).resolve()
    if not path.is_char_device():
        raise ValueError(f'Device is unavailable: {value}')
    return path


def start_lidar(port, attempt=1):
    node = Node(
        package='sllidar_ros2', executable='sllidar_node', name='sllidar_node', output='screen',
        parameters=[{'serial_port': str(port), 'serial_baudrate': 115200,
                     'frame_id': 'laser', 'angle_compensate': True}],
        remappings=[('scan', LaunchConfiguration('lidar_topic'))],
    )
    recent_output = b''
    stopping = False

    def on_output(event):
        nonlocal recent_output, stopping
        recent_output = (recent_output + event.text)[-4096:]
        # The A1 driver can stay alive after startScan times out.
        if not stopping and b'Can not start scan:' in recent_output:
            stopping = True
            return EmitEvent(event=SignalProcess(signal_number=signal.SIGINT,
                                                 process_matcher=matches_action(node)))
        return None

    def on_exit(_event, context):
        if context.is_shutdown:
            return []
        if attempt >= 3:
            reason = f'LiDAR failed to run on {port} after {attempt} attempts'
            return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]
        return [LogInfo(msg=f'Restarting LiDAR on {port} (attempt {attempt + 1}/3)'),
                TimerAction(period=1.0, actions=start_lidar(port, attempt + 1))]

    return [RegisterEventHandler(OnProcessIO(target_action=node, on_stdout=on_output, on_stderr=on_output)),
            RegisterEventHandler(OnProcessExit(target_action=node, on_exit=on_exit)), node]


def start_sensors(context):
    camera = device_path(LaunchConfiguration('camera_device').perform(context))
    lidar = device_path(LaunchConfiguration('lidar_port').perform(context))
    actions = []
    if camera is not None:
        number = camera.name.removeprefix('video')
        if camera.parent != Path('/dev') or not camera.name.startswith('video') or not number.isdecimal():
            raise ValueError(f'Expected a V4L2 device such as /dev/video0, got {camera}')
        camera_node = Node(
            package='hanyang_finals', executable='camera', name='track_camera', output='screen',
            parameters=[{'device_id': int(number), 'width': 640, 'height': 480,
                         'frequency': 20.0,
                         'frame_id': 'camera_optical_frame'}],
            remappings=[('image', LaunchConfiguration('camera_topic'))],
        )
        actions += [RegisterEventHandler(OnProcessExit(target_action=camera_node, on_exit=[
            EmitEvent(event=Shutdown(reason='USB camera node exited')),
        ])), camera_node]

    if lidar is not None:
        actions.extend(start_lidar(lidar))
    return actions
