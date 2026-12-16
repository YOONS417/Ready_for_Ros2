#!/usr/bin/env python3
"""실물 LIMO 및 Webots 시뮬레이션 공용 옵션 토글형 통합 런치 파일.

주요 사용 예:
1) [실물 디버깅] bringup/SLAM은 별도 터미널에 켜두고 미션 스택만 실행
   ros2 launch webots_ros2_limo mission_launch.py

2) [실물 최종 시연] bringup + SLAM + 가스 + 계기판 + 3D 스캔 전체 한 번에 실행
   ros2 launch webots_ros2_limo mission_launch.py \
     launch_bringup:=true launch_slam:=true enable_3d_scan:=true

3) [실물 주행/계기판 단독 테스트] SCD30 센서 없이 실행
   ros2 launch webots_ros2_limo mission_launch.py enable_gas_sensor:=false

4) [Webots 시뮬레이션]
   ros2 launch webots_ros2_limo mission_launch.py \
     mode:=sim launch_bringup:=true launch_slam:=true enable_gauge:=false
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory, get_packages_with_prefixes
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(val: str) -> bool:
    return str(val).strip().lower() in ('true', '1', 'yes', 'on')


def _launch_setup(context):
    pkg_dir = get_package_share_directory('webots_ros2_limo')
    installed_pkgs = get_packages_with_prefixes()

    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in ('real', 'sim'):
        raise RuntimeError(f"mode는 'real' 또는 'sim'이어야 합니다 (입력값: {mode})")

    launch_bringup = _as_bool(LaunchConfiguration('launch_bringup').perform(context))
    launch_slam = _as_bool(LaunchConfiguration('launch_slam').perform(context))
    enable_3d_scan = _as_bool(LaunchConfiguration('enable_3d_scan').perform(context))
    enable_gauge = _as_bool(LaunchConfiguration('enable_gauge').perform(context))
    stop_after_gas = _as_bool(LaunchConfiguration('stop_after_gas_found').perform(context))
    use_rviz = LaunchConfiguration('use_rviz').perform(context)
    drive = LaunchConfiguration('drive').perform(context)
    serial_port = LaunchConfiguration('serial_port').perform(context)
    scan_pattern = LaunchConfiguration('scan_pattern').perform(context)
    camera_topic = LaunchConfiguration('camera_topic').perform(context)

    # auto 설정 처리: real이면 SCD30 기본 ON, sim이면 기본 OFF
    gas_sensor_arg = LaunchConfiguration('enable_gas_sensor').perform(context).strip().lower()
    enable_gas_sensor = (mode == 'real') if gas_sensor_arg == 'auto' else _as_bool(gas_sensor_arg)

    req_th_arg = LaunchConfiguration('require_gas_threshold').perform(context).strip().lower()
    require_gas_threshold = enable_gas_sensor if req_th_arg == 'auto' else _as_bool(req_th_arg)

    use_sim_time = (mode == 'sim')
    params_file = os.path.join(pkg_dir, 'config', 'sim_params.yaml' if use_sim_time else 'real_params.yaml')
    cmd_vel_topic = '/cmd_vel_explorer' if enable_3d_scan else '/cmd_vel'

    actions = [
        LogInfo(msg=(
            f'[MissionLaunch] mode={mode}, use_sim_time={use_sim_time}, '
            f'bringup={launch_bringup}, slam={launch_slam}, '
            f'gas_sensor={enable_gas_sensor}, require_th={require_gas_threshold}, '
            f'gauge={enable_gauge}, 3d_scan={enable_3d_scan}, cmd_vel={cmd_vel_topic}'
        ))
    ]

    # ------------------------------------------------------------------
    # 1. 하드웨어 Bringup (실물: wego teleop_launch / 시뮬: Webots robot_launch)
    # ------------------------------------------------------------------
    base_delay = 0.0
    if launch_bringup:
        if mode == 'real':
            if 'wego' not in installed_pkgs:
                raise RuntimeError("실물 bringup을 켜려면 'wego' 패키지가 설치되어 있어야 합니다.")
            wego_dir = get_package_share_directory('wego')
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(wego_dir, 'launch', 'teleop_launch.py'))
            ))
            base_delay = 3.0
        else:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'robot_launch.py')),
                launch_arguments={
                    'drive': drive,
                    'mode': 'realtime',
                    'slam': 'false',
                    'nav': 'false',
                    'use_sim_time': 'true',
                }.items(),
            ))
            base_delay = 5.0

    # ------------------------------------------------------------------
    # 2. Cartographer SLAM
    # ------------------------------------------------------------------
    if launch_slam:
        if mode == 'real':
            if 'wego' not in installed_pkgs:
                raise RuntimeError("실물 SLAM을 켜려면 'wego' 패키지가 설치되어 있어야 합니다.")
            wego_dir = get_package_share_directory('wego')
            slam_action = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(wego_dir, 'launch', 'cartographer_launch.py'))
            )
        else:
            slam_action = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'cartographer_launch.py')),
                launch_arguments={
                    'use_sim_time': 'true',
                    'use_rviz': use_rviz,
                }.items(),
            )

        if base_delay > 0.0:
            actions.append(TimerAction(period=base_delay, actions=[slam_action]))
        else:
            actions.append(slam_action)

    # ------------------------------------------------------------------
    # 3. 센서 · 3D 스캔 중계기 · Action 서버 · 계기판 비전 노드
    # ------------------------------------------------------------------
    core_nodes = []

    if enable_gas_sensor:
        core_nodes.append(Node(
            package='webots_ros2_limo',
            executable='scd30_serial_bridge',
            name='scd30_serial_bridge',
            output='screen',
            parameters=[params_file, {
                'use_sim_time': use_sim_time,
                'port': serial_port,
            }],
        ))
        core_nodes.append(Node(
            package='webots_ros2_limo',
            executable='scd30_characterization_logger',
            name='scd30_characterization_logger',
            output='screen',
            parameters=[params_file, {
                'use_sim_time': use_sim_time,
            }],
        ))

    # 3D 스캔 활성화 시 auto_scan_node.py를 가장 먼저 띄워 /cmd_vel_explorer -> /cmd_vel 중계 시작
    if enable_3d_scan:
        scan_script = os.path.join(pkg_dir, 'depth_3d_scan', 'auto_scan_node.py')
        core_nodes.append(ExecuteProcess(
            cmd=[
                sys.executable, scan_script,
                '--ros-args',
                '-p', f'use_sim_time:={"true" if use_sim_time else "false"}',
                '-p', 'start:=service',
                '-p', f'pattern:={scan_pattern}',
                '-p', 'explorer_cmd_topic:=/cmd_vel_explorer',
            ],
            output='screen',
        ))

    core_nodes.append(Node(
        package='webots_ros2_limo',
        executable='navigation_action_server',
        name='navigation_action_server',
        output='screen',
        parameters=[params_file, {
            'use_sim_time': use_sim_time,
            'cmd_vel_topic': cmd_vel_topic,
        }],
    ))

    core_nodes.append(Node(
        package='webots_ros2_limo',
        executable='gas_tracker_action_server',
        name='gas_tracker_action_server',
        output='screen',
        parameters=[params_file, {
            'use_sim_time': use_sim_time,
            'cmd_vel_topic': cmd_vel_topic,
        }],
    ))

    if enable_gauge:
        core_nodes.append(Node(
            package='webots_ros2_limo',
            executable='limo_gauge_demo',
            name='limo_gauge_all_in_one',
            output='screen',
            arguments=['--topic', camera_topic],
            parameters=[{'use_sim_time': use_sim_time}],
        ))

    if base_delay > 0.0:
        actions.append(TimerAction(period=base_delay + 1.0, actions=core_nodes))
    else:
        actions.extend(core_nodes)

    # ------------------------------------------------------------------
    # 4. BT 코디네이터 (Action 서버 및 스캔 서비스가 올라온 뒤 2.5초 후 기동)
    # ------------------------------------------------------------------
    bt_node = Node(
        package='webots_ros2_limo',
        executable='mission_bt_node',
        name='mission_bt_node',
        output='screen',
        parameters=[params_file, {
            'use_sim_time': use_sim_time,
            'cmd_vel_topic': cmd_vel_topic,
            'require_gas_threshold': require_gas_threshold,
            'enable_3d_scan': enable_3d_scan,
            'enable_gauge_inspection': enable_gauge,
            'stop_after_gas_found': stop_after_gas,
        }],
    )
    bt_delay = (base_delay + 3.5) if base_delay > 0.0 else 2.5
    actions.append(TimerAction(period=bt_delay, actions=[bt_node]))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='real',
            description='실행 환경 선택: real(실물 LIMO) 또는 sim(Webots 시뮬레이터)',
        ),
        DeclareLaunchArgument(
            'launch_bringup', default_value='false',
            description='하드웨어 teleop_launch(real) 또는 Webots robot_launch(sim) 동시 실행 여부',
        ),
        DeclareLaunchArgument(
            'launch_slam', default_value='false',
            description='Cartographer SLAM 동시 실행 여부',
        ),
        DeclareLaunchArgument(
            'enable_gas_sensor', default_value='auto',
            description='SCD30 시리얼 브리지·로거 실행 여부 (auto: real=true, sim=false)',
        ),
        DeclareLaunchArgument(
            'require_gas_threshold', default_value='auto',
            description='BT 기준선 수신 대기 여부 (auto: enable_gas_sensor와 동일)',
        ),
        DeclareLaunchArgument(
            'enable_3d_scan', default_value='false',
            description='true 시 auto_scan_node 실행 및 /cmd_vel_explorer 자동 리매핑',
        ),
        DeclareLaunchArgument(
            'scan_pattern', default_value='arc',
            description='3D 스캔 패턴 (arc 또는 panorama)',
        ),
        DeclareLaunchArgument(
            'enable_gauge', default_value='true',
            description='계기판 비전 판독 노드(limo_gauge_demo) 및 BT 2순위 점검 활성화 여부',
        ),
        DeclareLaunchArgument(
            'stop_after_gas_found', default_value='false',
            description='true 시 가스 역추적(+3D 스캔) 1회 완료 후 최종 정지',
        ),
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyACM0',
            description='SCD30 아두이노 시리얼 포트 경로',
        ),
        DeclareLaunchArgument(
            'camera_topic', default_value='/camera/color/image_raw',
            description='계기판 판독 노드가 구독할 컬러 카메라 토픽',
        ),
        DeclareLaunchArgument(
            'drive', default_value='diff',
            description='Webots 구동 방식 (diff 또는 mecanum)',
        ),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Webots SLAM 실행 시 RViz2 표시 여부',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
