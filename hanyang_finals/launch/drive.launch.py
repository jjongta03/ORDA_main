"""센서 + 모터 브리지 + 주행 노드(hanyang_finals/driving.py)를 함께 실행합니다."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from hanyang_finals.sensor_launch import sensor_arguments, start_sensors


def generate_launch_description():
    default_config = Path(get_package_share_directory('hanyang_finals')) / 'config' / 'drive.yaml'
    topics = {
        'camera_topic': '/camera/image_raw',
        'lidar_topic': '/scan',
        'motor_topic': '/motor',
    }
    enable_motion = LaunchConfiguration('enable_motion')
    motor_bridge = Node(
        package='hanyang_finals', executable='motor_serial', name='track_motor_serial', output='screen',
        parameters=[{'port': ParameterValue(LaunchConfiguration('motor_port'), value_type=str)}],
        remappings=[('motor_topic', LaunchConfiguration('motor_topic'))],
        condition=IfCondition(enable_motion),
    )
    drive = Node(
        package='hanyang_finals', executable='drive', name='track_drive', output='screen',
        parameters=[LaunchConfiguration('params_file'),
                    {'enable_motion': ParameterValue(enable_motion, value_type=bool)}],
        remappings=[(name, LaunchConfiguration(name)) for name in topics],
    )
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(default_config)),
        *(DeclareLaunchArgument(name, default_value=value) for name, value in topics.items()),
        DeclareLaunchArgument('motor_port', default_value='/dev/arduino', description='Arduino serial device'),
        DeclareLaunchArgument('enable_motion', default_value='true',
                              description='false: run the driver without the motor bridge'),
        *sensor_arguments(),
        OpaqueFunction(function=start_sensors),
        RegisterEventHandler(OnProcessExit(target_action=motor_bridge, on_exit=[
            EmitEvent(event=Shutdown(reason='Motor serial node exited')),
        ])),
        RegisterEventHandler(OnProcessExit(target_action=drive, on_exit=[
            EmitEvent(event=Shutdown(reason='Driving node exited')),
        ])),
        motor_bridge,
        drive,
    ])
