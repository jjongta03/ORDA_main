"""차량 점검: 카메라·라이다를 켜고 카메라 화면과 라이다 화면(lidar_view)을 띄웁니다. 모터에는 중립(steer 90, speed 90)만 보냅니다 (차는 움직이지 않음)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from hanyang_finals.sensor_launch import start_sensors


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera_device', default_value='/dev/video0',
                              description='USB camera device; empty to skip the camera'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0',
                              description='RPLIDAR A1 serial port; empty to skip the LiDAR'),
        DeclareLaunchArgument('camera_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('lidar_topic', default_value='/scan'),
        DeclareLaunchArgument('show_camera', default_value='true', description='Open rqt_image_view'),
        DeclareLaunchArgument('show_lidar', default_value='true', description='Open the top-down LiDAR view (front is up)'),
        DeclareLaunchArgument('motor_check', default_value='true',
                              description='Send neutral only (steer 90, speed 90) and check the Arduino reply'),
        DeclareLaunchArgument('motor_port', default_value='/dev/arduino', description='Arduino serial device'),
        OpaqueFunction(function=start_sensors),
        Node(package='rqt_image_view', executable='rqt_image_view', name='camera_view', output='screen',
             arguments=[LaunchConfiguration('camera_topic')],
             condition=IfCondition(LaunchConfiguration('show_camera'))),
        Node(package='hanyang_finals', executable='lidar_view', name='lidar_view', output='screen',
             remappings=[('scan', LaunchConfiguration('lidar_topic'))],
             condition=IfCondition(LaunchConfiguration('show_lidar'))),
        ExecuteProcess(cmd=['ros2', 'run', 'hanyang_finals', 'motor_check', '--port', LaunchConfiguration('motor_port')],
                       output='screen', condition=IfCondition(LaunchConfiguration('motor_check'))),
    ])
