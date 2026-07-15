"""
전체 센서·모터 노드 launch 파일.

사용법:
    ros2 launch automobile_sensors sensors.launch.py
    ros2 launch automobile_sensors sensors.launch.py \
        front_cam:=0 rear_cam:=2 lidar_port:=/dev/ttyUSB1
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('front_cam',    default_value='0',
                              description='전방 카메라 index'),
        DeclareLaunchArgument('rear_cam',     default_value='1',
                              description='후방 카메라 index'),
        DeclareLaunchArgument('lidar_port',   default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('arduino_port', default_value='/dev/ttyACM0'),
    ]

    pkg = 'automobile_sensors'

    # ── 카메라 ──────────────────────────────────────────────────
    camera_front = Node(pkg=pkg, executable='camera_front_node',
        parameters=[{'camera_index': LaunchConfiguration('front_cam'),
                     'width': 1280, 'height': 720, 'fps': 30}],
        output='screen')

    camera_rear = Node(pkg=pkg, executable='camera_rear_node',
        parameters=[{'camera_index': LaunchConfiguration('rear_cam'),
                     'width': 1280, 'height': 720, 'fps': 30}],
        output='screen')

    # ── LiDAR ────────────────────────────────────────────────────
    lidar = Node(pkg=pkg, executable='lidar_node',
        parameters=[{'port': LaunchConfiguration('lidar_port'),
                     'baudrate': 115200, 'frame_id': 'laser'}],
        output='screen')

    # ── Arduino 브릿지 ───────────────────────────────────────────
    bridge = Node(pkg=pkg, executable='arduino_bridge_node',
        parameters=[{'port': LaunchConfiguration('arduino_port'),
                     'baudrate': 115200}],
        output='screen')

    # ── 초음파 6채널 ─────────────────────────────────────────────
    us_nodes = [
        Node(pkg=pkg, executable=f'ultrasonic_{name}_node', output='screen')
        for name in ('front_left', 'front_center', 'front_right',
                     'rear_left',  'rear_center',  'rear_right')
    ]

    # ── 모터 3채널 ───────────────────────────────────────────────
    motor_nodes = [
        Node(pkg=pkg, executable='motor_left_node',  output='screen'),
        Node(pkg=pkg, executable='motor_right_node', output='screen'),
        Node(pkg=pkg, executable='motor_steering_node',
             parameters=[{'dead_zone': 10, 'max_steer': 180}],
             output='screen'),
    ]

    return LaunchDescription(
        args + [camera_front, camera_rear, lidar, bridge] + us_nodes + motor_nodes
    )
