"""Nav2 (upstream nav2.yaml: AMCL + MPPI + collision_monitor) + 발제 경기장 지도.

  ros2 launch recycle_bringup navigation.launch.py                         # 실물
  ros2 launch recycle_bringup navigation.launch.py use_sim_time:=true      # Isaac (sim/run.sh 가 사용)

collision_monitor 출력 /cmd_vel 은 Safety Gate 가 받는다 (recycle_bringup/robot.launch.py).
지도: maps/project3.yaml (sim/make_map.py 가 발제 에셋 좌표로 생성, map 원점 = 경기장 원점).
AMCL 초기 자세는 시작 구역 (0.55, 0.55, 0) — 다르면 initial_pose 인자로.
"""
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import drive_speed  # noqa: E402  (config/drive_speed.yaml)


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    # 주행 속도는 config/drive_speed.yaml (인자로 따로 주면 그 값)
    speed = drive_speed.load(arg('drive_speed'))

    def lim(name, key):
        v = arg(name)
        return v if v else str(speed[key])

    vx_max, wz_max, ax_max, az_max = (lim('vx_max', 'max_linear'), lim('wz_max', 'max_angular'),
                                      lim('ax_max', 'max_linear_accel'), lim('az_max', 'nav_angular_accel'))
    x, y, yaw = (float(v) for v in arg('initial_pose').split())
    import math
    qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
    pose = ('{header: {frame_id: map}, pose: {pose: {position: {x: %f, y: %f}, orientation: {z: %f, w: %f}}, '
            'covariance: [0.04,0,0,0,0,0, 0,0.04,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.03]}}'
            % (x, y, qz, qw))
    # upstream nav2.yaml 의 footprint 는 팔을 접은 상태 기준 (좌우 ±0.16). 물체를 옆(왼쪽)에 들고 운반하면
    # 왼쪽으로 약 0.2 m 까지 나와 벽 모서리에 걸렸다 (Isaac) → 왼쪽을 넓힌 footprint 로 덮어쓴다.
    # AMCL 갱신 기준: upstream 0.25 m / 0.2 rad 는 받침대 옆 짧은 직진·제자리 회전에서 거의 갱신되지 않아
    # 위치가 20 cm 넘게 어긋난 채 남았다 (Isaac) → 더 자주 갱신.
    # MPPI·복구 동작 속도·가속 한계는 config/drive_speed.yaml (Safety Gate 상한과 같은 파일) 에서.
    # upstream 은 1.9 rad/s, 3.5 rad/s² 를 계획해 Gate 가 잘라내며 덜컹였고, 옆에 든 물품이 회전 중 빠졌다 (Isaac).
    params = RewrittenYaml(source_file=arg('params_file'), param_rewrites={
        'footprint': arg('footprint'), 'update_min_d': arg('amcl_update_min_d'),
        'update_min_a': arg('amcl_update_min_a'), 'vx_max': vx_max, 'wz_max': wz_max,
        'ax_max': ax_max, 'ax_min': '-' + ax_max, 'az_max': az_max,
        # 후진도 같은 한계로 (upstream vx_min -0.20 은 Gate 0.15 를 넘어 잘림)
        'vx_min': '-' + vx_max,
        # 진행 판정: upstream "10 s 안에 0.5 m" 는 물품을 든 동안 절반 속도(0.075 m/s, mission carry_speed_scale)에서
        # 제자리 회전이 끼면 지킬 수 없어 수거함 가는 길에 계속 실패했다 (Isaac) → 시간을 늘린다
        'movement_time_allowance': arg('movement_time_allowance'),
        # 복구 동작(spin) 도 같은 한계로 (upstream 1.0 rad/s, 3.2 rad/s²)
        'max_rotational_vel': wz_max, 'rotational_acc_lim': az_max}, convert_types=True)
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(share('nav2_bringup')) / 'launch/bringup_launch.py')), launch_arguments={
                'map': arg('map'), 'use_sim_time': arg('use_sim_time'), 'params_file': params,
                'autostart': 'true', 'use_keepout_zones': 'false', 'use_speed_zones': 'false',
            }.items()),
        # AMCL 이 뜬 뒤 초기 자세 (AMCL 은 /initialpose 를 구독)
        TimerAction(period=float(arg('initial_pose_delay')), actions=[ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '--once', '-w', '1', '/initialpose',
                 'geometry_msgs/msg/PoseWithCovarianceStamped', pose], output='screen')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(Path(share('recycle_bringup')) / 'maps/project3.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(
            Path(share('turtlebot3_manipulation_bringup')) / 'config/nav2.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('initial_pose', default_value='0.55 0.55 0.0', description='x y yaw(rad), map 기준'),
        DeclareLaunchArgument('footprint', default_value='[[-0.205,-0.16],[0.125,-0.16],[0.125,0.22],[-0.205,0.22]]',
                              description='base_link 기준 [m]. 왼쪽 0.22 = 옆 운반 자세의 팔·물체'),
        DeclareLaunchArgument('amcl_update_min_d', default_value='0.1', description='AMCL 갱신 이동 거리 [m]'),
        DeclareLaunchArgument('amcl_update_min_a', default_value='0.1', description='AMCL 갱신 회전 [rad]'),
        DeclareLaunchArgument('movement_time_allowance', default_value='30.0',
                              description='Nav2 진행 판정: 이 시간 안에 0.5 m 못 가면 실패 [s] (upstream 10)'),
        DeclareLaunchArgument('drive_speed', default_value=drive_speed.default_path(),
                              description='주행 속도 파일 (Gate·Nav2·mission 공통)'),
        DeclareLaunchArgument('vx_max', default_value='', description='MPPI 최대 전진 [m/s] (비우면 drive_speed.max_linear)'),
        DeclareLaunchArgument('wz_max', default_value='', description='MPPI 최대 회전 [rad/s] (비우면 drive_speed.max_angular)'),
        DeclareLaunchArgument('ax_max', default_value='', description='MPPI 최대 가속·감속 [m/s²] (비우면 drive_speed.max_linear_accel)'),
        DeclareLaunchArgument('az_max', default_value='', description='MPPI 최대 각가속 [rad/s²] (비우면 drive_speed.nav_angular_accel)'),
        DeclareLaunchArgument('initial_pose_delay', default_value='8.0'),
        OpaqueFunction(function=start),
    ])
