"""인식: object_localizer (C++) + 선택: 2D 탐지기, VLM 판단.

  # Pi: 깊이 원본을 Wi-Fi 로 보내지 않도록 localizer 는 Pi 에서
  ros2 launch recycle_perception perception.launch.py
  # 시뮬레이션: 색상 탐지 + VLM (Ollama) 기록만
  ros2 launch recycle_perception perception.launch.py detector:=sim_color vlm:=true vlm_enforce:=false use_sim_time:=true

2D 탐지기(실물용)는 아직 정하지 않았다 (todo.md #3). detector:=none 이면 /recycle/detections_2d 를 다른 곳에서 받는다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    params = arg('params_file')
    common = {'use_sim_time': arg('use_sim_time').lower() == 'true'}
    nodes = []
    if arg('localizer') == 'true':
        loc = {'target_frame': arg('target_frame')} if arg('target_frame') else {}
        nodes.append(Node(package='recycle_perception', executable='object_localizer', name='object_localizer',
                          output='screen', parameters=[params, common, loc]))
    if arg('detector') == 'region':  # 받침대·수거함 영역 위 물품 (깊이 + 지도, 발제 경기장)
        nodes.append(Node(package='recycle_perception', executable='region_item_detector',
                          name='region_item_detector', output='screen',
                          parameters=[arg('region_params'), common]))
    if arg('detector') == 'sim_color':
        nodes.append(Node(package='recycle_perception_py', executable='sim_color_detector',
                          name='sim_color_detector', output='screen', parameters=[params, common]))
    if arg('vlm') == 'true':
        over = {'enforce': arg('vlm_enforce') == 'true'}
        if arg('vlm_model'):
            over['model'] = arg('vlm_model')
        if arg('ollama_url'):
            over['ollama_url'] = arg('ollama_url')
        nodes.append(Node(package='recycle_perception_py', executable='vlm_verifier', name='vlm_verifier',
                          output='screen', parameters=[params, common, over]))
    return nodes


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('recycle_perception'), 'config', 'perception.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('localizer', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('detector', default_value='none', choices=['none', 'sim_color', 'region'],
                              description='region = 받침대·수거함 위 물품 (깊이+지도), sim_color 는 시뮬레이션 전용'),
        DeclareLaunchArgument('region_params', default_value=os.path.join(
            get_package_share_directory('recycle_bringup'), 'config', 'project3_arena.yaml')),
        DeclareLaunchArgument('target_frame', default_value=''),
        DeclareLaunchArgument('vlm', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('vlm_enforce', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('vlm_model', default_value=''),
        DeclareLaunchArgument('ollama_url', default_value=''),
        OpaqueFunction(function=_setup),
    ])
