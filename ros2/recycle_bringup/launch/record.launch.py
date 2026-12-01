"""rosbag2 기록: 모델 원출력(탐지) → 미션 판단 → Gate 판단 → 실제 명령을 재현할 수 있게 남긴다.

  ros2 launch recycle_bringup record.launch.py                       # 기본 (영상 제외)
  ros2 launch recycle_bringup record.launch.py images:=true          # 압축 컬러 영상 포함
"""
import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

TOPICS = [
    '/tf', '/tf_static', '/robot_description', '/joint_states', '/odom', '/scan',
    '/cmd_vel', '/safety/cmd_vel_out', '/safety/events', '/safety/status',
    '/recycle/detections_2d', '/recycle/objects', '/mission/status',
    '/arm_task/_action/feedback', '/arm_task/_action/status',
    '/camera/color/camera_info',
]


def start(context):
    out = LaunchConfiguration('output').perform(context) or os.path.expanduser(
        time.strftime('~/recycle_bags/recycle_%Y%m%d_%H%M%S'))
    topics = list(TOPICS)
    if LaunchConfiguration('images').perform(context) == 'true':
        topics += ['/camera/color/image_raw/compressed', '/recycle/debug_image/compressed']
    os.makedirs(os.path.dirname(out), exist_ok=True)
    return [ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', out, *topics], output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('output', default_value='', description='기본 ~/recycle_bags/recycle_<시각>'),
        DeclareLaunchArgument('images', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=start),
    ])
