from setuptools import setup


setup(
    name='hanyang_finals',
    version='0.1.0',
    packages=['hanyang_finals'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/hanyang_finals']),
        ('share/hanyang_finals', ['package.xml']),
        ('share/hanyang_finals/config', ['config/drive.yaml']),
        ('share/hanyang_finals/launch', ['launch/drive.launch.py', 'launch/vehicle_test.launch.py']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'camera = hanyang_finals.camera:main',
        'drive = hanyang_finals.driving:main',
        'lidar_view = hanyang_finals.lidar_view:main',
        'start_key = hanyang_finals.start_key:main',
        'motor_serial = hanyang_finals.motor:motor_main',
        'motor_check = hanyang_finals.motor:motor_check_main',
    ]},
)
