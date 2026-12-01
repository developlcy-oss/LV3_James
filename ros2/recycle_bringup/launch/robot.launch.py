"""Pi 에서 실행: waffle 하드웨어·컨트롤러 + Safety Gate + 팔 작업 서버.

upstream turtlebot3_manipulation_bringup/robot.launch.py (9fbf0c1) 와 같은 URDF·컨트롤러 설정·드라이버를
쓰되, 컨트롤러 입력 토픽을 Safety Gate 전용 이름으로 remap 해서 바퀴·팔 명령이 Gate 를 거치게 한다.

  ros2 launch recycle_bringup robot.launch.py                 # 실물 (hardware)
  ros2 launch recycle_bringup robot.launch.py mode:=mock      # 하드웨어 없이 (mock_components)
  ros2 launch recycle_bringup robot.launch.py mode:=isaac     # Isaac Sim (sim/run.sh 가 사용)
"""
import sys
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, str(Path(__file__).resolve().parent))
import drive_speed  # noqa: E402  (config/drive_speed.yaml)

# 컨트롤러가 실제로 구독하는 이름 (Gate 만 여기에 publish / 액션 요청)
INTERNAL = {
    'cmd_vel': '/safety/cmd_vel_out',
    'arm_topic': '/safety/internal/arm_joint_trajectory',
    'gripper_topic': '/safety/internal/gripper_joint_trajectory',
    'arm_action': '/safety/internal/arm_controller/follow_joint_trajectory',
    'gripper_action': '/safety/internal/gripper_controller/follow_joint_trajectory',
}


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    sim = mode == 'isaac'
    clock = {'use_sim_time': sim}
    description = Path(share('turtlebot3_manipulation_description'))
    model = xacro.process_file(str(description / 'urdf/turtlebot3_manipulation.urdf.xacro'), mappings={
        'use_sim': str(sim).lower(),
        'use_fake_hardware': str(mode == 'mock').lower(),
        'opencr_port': arg('opencr_port'),
        'camera_mount_xyz': arg('camera_mount_xyz'),
        'camera_mount_rpy': arg('camera_mount_rpy'),
    }).toxml()
    controller_config = str(Path(share('turtlebot3_manipulation_bringup')) / 'config/hardware_controller_manager.yaml')
    controllers = ['joint_state_broadcaster', 'diff_drive_controller', 'arm_controller', 'gripper_controller']
    remaps = [
        f"/diff_drive_controller/cmd_vel:={INTERNAL['cmd_vel']}",
        '/diff_drive_controller/odom:=/odom',
        '/imu_broadcaster/imu:=/imu',
        f"/arm_controller/joint_trajectory:={INTERNAL['arm_topic']}",
        f"/gripper_controller/joint_trajectory:={INTERNAL['gripper_topic']}",
    ]
    if arg('hide_controller_actions') == 'true':
        remaps += [f"/arm_controller/follow_joint_trajectory:={INTERNAL['arm_action']}",
                   f"/gripper_controller/follow_joint_trajectory:={INTERNAL['gripper_action']}"]
    hide = arg('hide_controller_actions') == 'true'

    speed = drive_speed.load(arg('drive_speed'))
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[clock, {'robot_description': ParameterValue(model, value_type=str)}]),
        Node(package='controller_manager', executable='ros2_control_node', parameters=[clock, controller_config]),
        Node(package='recycle_safety_gate', executable='safety_gate', output='screen',
             parameters=[arg('safety_params'), clock, {
                 'require_heartbeat': arg('require_heartbeat') == 'true',
                 'stream.enabled': arg('safety_stream') == 'true',
                 # 바퀴 상한은 config/drive_speed.yaml (Nav2·mission 과 같은 파일)
                 'base.max_linear': speed['max_linear'], 'base.max_angular': speed['max_angular'],
                 'base.max_linear_accel': speed['max_linear_accel'],
                 'base.max_angular_accel': speed['max_angular_accel'],
                 'arm.downstream_action': INTERNAL['arm_action'] if hide else '/arm_controller/follow_joint_trajectory',
                 'gripper.downstream_action':
                     INTERNAL['gripper_action'] if hide else '/gripper_controller/follow_joint_trajectory',
             }]),
        Node(package='recycle_manipulation', executable='arm_task_server', output='screen',
             parameters=[arg('manipulation_params'), clock]),
    ]
    if mode == 'hardware':
        controllers.append('imu_broadcaster')
        nodes.append(Node(package='coin_d4_driver', executable='single_coin_d4_node',
                          parameters=[str(Path(share('coin_d4_driver')) / 'params/single_lidar_node.yaml'),
                                      {'port': arg('lidar_port'), 'frame_id': 'base_scan'}]))
        if arg('camera') == 'true':
            nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(Path(share('realsense2_camera')) / 'launch/rs_launch.py')), launch_arguments={
                    'camera_namespace': '', 'camera_name': 'camera',
                    'align_depth.enable': 'true', 'enable_sync': 'true',
                    'enable_infra1': 'false', 'enable_infra2': 'false',
                    'depth_module.depth_profile': arg('camera_profile'),
                    'rgb_camera.color_profile': arg('camera_profile'),
                }.items()))
    nodes.append(Node(package='controller_manager', executable='spawner',
                      arguments=[*controllers, '--param-file', controller_config, '--activate-as-group',
                                 '--switch-timeout', '120', '--controller-ros-args',
                                 ' '.join(f'-r {r}' for r in remaps)]))
    return nodes


def generate_launch_description():
    bringup = Path(share('recycle_bringup')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'mock', 'isaac']),
        DeclareLaunchArgument('opencr_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_profile', default_value='640,480,15',
                              description='D435 해상도·fps. Wi-Fi 대역폭 때문에 기본 15 fps'),
        DeclareLaunchArgument('camera_mount_xyz', default_value='0.1061547 0 0.065'),
        DeclareLaunchArgument('camera_mount_rpy', default_value='0 0 0'),
        DeclareLaunchArgument('require_heartbeat', default_value='false', choices=['true', 'false'],
                              description='true 면 /safety/heartbeat 가 끊길 때 정지 (mission 이 발행)'),
        DeclareLaunchArgument('drive_speed', default_value=drive_speed.default_path(),
                              description='주행 속도 파일 (Gate·Nav2·mission 공통)'),
        DeclareLaunchArgument('safety_stream', default_value='false', choices=['true', 'false'],
                              description='true 면 Safety Gate 연속 스트림 모드 (VLA 처럼 작은 한 걸음씩, 실험용)'),
        DeclareLaunchArgument('hide_controller_actions', default_value='true', choices=['true', 'false'],
                              description='컨트롤러 액션도 내부 이름으로 숨겨 Gate 우회를 막는다'),
        DeclareLaunchArgument('safety_params', default_value=str(
            Path(share('recycle_safety_gate')) / 'config/safety_gate.yaml')),
        DeclareLaunchArgument('manipulation_params', default_value=str(bringup / 'manipulation.yaml')),
        OpaqueFunction(function=start),
    ])
