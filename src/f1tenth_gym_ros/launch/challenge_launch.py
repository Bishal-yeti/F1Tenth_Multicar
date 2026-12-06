"""
Final-Project launch file: Static-Obstacle, Solo lidar_race_node Comparison, and 4-Car Dynamic Overtaking.

  ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static
  ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static_lidar
  ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic
  ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic record:=true bag_name:=f1tenth_run_02

- `static`       : Main (ego) car alone with `main_overtake_node` on Sakhir_map_edited_01.
- `static_lidar` : Main (ego) car alone with `lidar_race_node` on Sakhir_map_edited_01 (solo comparison).
- `dynamic`      : Main car (`main_overtake_node`) + 3 real URDF opponents (`lidar_race_node`) @ 5 m spacing.

When `gui:=true`, RViz2 and the dedicated Multi-Car Live Telemetry & Lap Monitor window (`race_monitor_node`)
open together while background/controller logs are kept out of the terminal.
"""
import logging
import math
import os
import sys
import yaml
import launch.logging
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import Command, LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

# Keep ros2 launch terminal clean (only critical launch errors reach screen)
launch.logging.launch_config.level = logging.ERROR
QUIET_OUT = {'stdout': 'log', 'stderr': 'log'}

# Original Sakhir spawn (30.78, -22.72, -2.635) +0.65m clear lane; 3 opp robots 5m, 10m, 15m ahead
EGO = (31.0954, -23.2884, -2.635)
SPACING = 5.0


def _setup(context, *args, **kwargs):
    share = get_package_share_directory('f1tenth_gym_ros')
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('static', 'static_lidar', 'dynamic'):
        raise ValueError(f"Unsupported mode '{mode}'. Use static, static_lidar, or dynamic.")
    map_name = LaunchConfiguration('map').perform(context)
    opp_max_speed = float(LaunchConfiguration('opp_max_speed').perform(context))
    opp_min_speed = float(LaunchConfiguration('opp_min_speed').perform(context))
    gui_enabled = LaunchConfiguration('gui').perform(context).lower() == 'true'
    record = LaunchConfiguration('record').perform(context).lower() == 'true'
    bag_name = LaunchConfiguration('bag_name').perform(context)

    cfg = yaml.safe_load(open(os.path.join(share, 'config', 'sim.yaml')))['bridge']['ros__parameters']
    n_opp = 3 if mode == 'dynamic' else 0
    num_cars = 1 + n_opp
    cfg['num_agent'] = num_cars
    cfg['map_path'] = os.path.join(share, 'maps', map_name)
    cfg['sx'], cfg['sy'], cfg['stheta'] = EGO
    for k in range(1, n_opp + 1):
        d = SPACING * k
        cfg[f'sx{k}'] = EGO[0] + d * math.cos(EGO[2])
        cfg[f'sy{k}'] = EGO[1] + d * math.sin(EGO[2])
        cfg[f'stheta{k}'] = EGO[2]

    rviz_src = os.path.abspath(os.path.join(share, '..', '..', '..', '..', 'src', 'f1tenth_gym_ros', 'launch', 'gym_bridge.rviz'))
    rviz_cfg = rviz_src if os.path.exists(rviz_src) else os.path.join(share, 'launch', 'gym_bridge.rviz')
    wsl_env = {'LIBGL_ALWAYS_SOFTWARE': '1', 'GALLIUM_DRIVER': 'llvmpipe'} if os.path.exists('/mnt/wslg') else {}

    os.makedirs('data/final_project', exist_ok=True)
    if mode == 'static_lidar':
        csv = 'data/final_project/ros_solo_lidar_race_laps.csv'
        gains_csv = 'data/final_project/ros_solo_lidar_race_gains.csv'
    elif mode == 'static':
        csv = 'data/final_project/ros_challenge1_static_laps.csv'
        gains_csv = 'data/final_project/ros_challenge1_gains.csv'
    else:
        csv = 'data/final_project/ros_challenge2_dynamic_laps.csv'
        gains_csv = 'data/final_project/ros_challenge2_gains.csv'

    if gui_enabled:
        sys.stdout.write(
            f"[F1Tenth_Multicar] Running mode={mode} | map={map_name} | cars={num_cars}\n"
            "[F1Tenth_Multicar] Live telemetry & all-car lap table open in the Race Monitor window. Press Ctrl+C to stop.\n"
        )
    else:
        sys.stdout.write(
            f"[F1Tenth_Multicar] Running headless mode={mode} | map={map_name} | cars={num_cars} | csv={csv}\n"
        )
    sys.stdout.flush()

    actions = [
        Node(package='rviz2', executable='rviz2', name='rviz', arguments=['-d', rviz_cfg],
             output=QUIET_OUT, additional_env=wsl_env, condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='controllers', executable='race_monitor_node', name='race_monitor_node',
             output=QUIET_OUT, condition=IfCondition(LaunchConfiguration('gui')),
             parameters=[{
                 'mode': mode,
                 'map_name': map_name,
                 'num_cars': num_cars,
                 'target_laps': 10,
                 'csv_log_path': 'data/final_project/ros_multicar_all_cars_laps.csv',
             }]),
        Node(package='f1tenth_gym_ros', executable='gym_bridge', name='bridge',
             parameters=[cfg], output=QUIET_OUT),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             arguments=['--ros-args', '--log-level', 'warn'], output=QUIET_OUT,
             parameters=[{'yaml_filename': cfg['map_path'] + '.yaml', 'topic': 'map', 'frame_id': 'map'}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
             arguments=['--ros-args', '--log-level', 'warn'], output=QUIET_OUT,
             parameters=[{'autostart': True, 'node_names': ['map_server']}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='ego_robot_state_publisher',
             arguments=['--ros-args', '--log-level', 'warn'], output=QUIET_OUT,
             parameters=[{'robot_description': Command(['xacro ', os.path.join(share, 'launch', 'ego_racecar.xacro')])}],
             remappings=[('/robot_description', 'ego_robot_description')]),
    ]
    opp_specs = [
        ('opp_robot_state_publisher', 'opp_racecar.xacro', 'opp_robot_description'),
        ('opp2_robot_state_publisher', 'opp_racecar2.xacro', 'opp2_robot_description'),
        ('opp3_robot_state_publisher', 'opp_racecar3.xacro', 'opp3_robot_description'),
    ]
    for k in range(n_opp):
        node_name, xacro_name, desc_topic = opp_specs[k]
        actions.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher', name=node_name,
            arguments=['--ros-args', '--log-level', 'warn'], output=QUIET_OUT,
            parameters=[{'robot_description': Command(['xacro ', os.path.join(share, 'launch', xacro_name)])}],
            remappings=[('/robot_description', desc_topic)]))

    if mode == 'static_lidar':
        controllers = [Node(
            package='controllers',
            executable='lidar_race_node',
            name='lidar_race_node',
            output=QUIET_OUT,
            parameters=[{
                'adaptive_pace': True,
                'side_guard': False,
                'quiet': True,
                'target_laps': 10,
                'stop_after_target_laps': True,
                'scan_topic': '/scan',
                'odom_topic': '/ego_racecar/odom',
                'drive_topic': '/drive',
                'robot_frame': 'ego_racecar/base_link',
                'enable_gui': False,
                'enable_hud': True,
                'enable_csv': True,
                'csv_log_path': csv,
                'gains_csv_path': gains_csv,
            }],
        )]
    else:
        controllers = [Node(
            package='controllers',
            executable='main_overtake_node',
            name='main_overtake_node',
            output=QUIET_OUT,
            parameters=[{
                'csv_log_path': csv,
                'gains_csv_path': gains_csv,
                'target_laps': 10,
                'enable_gui': False,
                'quiet': True,
            }],
        )]
    for k in range(1, n_opp + 1):
        sfx = '' if k == 1 else str(k)
        ns = 'opp_racecar' + sfx
        controllers.append(Node(
            package='controllers',
            executable='lidar_race_node',
            name=f'opp_lidar_{k}',
            output=QUIET_OUT,
            parameters=[{
                'adaptive_pace': False,
                'side_guard': True,
                'quiet': True,
                'max_speed': opp_max_speed,
                'min_speed': opp_min_speed,
                'stop_after_target_laps': False,
                'scan_topic': '/opp_scan' + sfx,
                'odom_topic': f'/{ns}/odom',
                'drive_topic': '/opp_drive' + sfx,
                'robot_frame': f'{ns}/base_link',
                'enable_gui': False,
                'enable_hud': False,
                'enable_csv': False,
            }],
        ))
    actions.append(TimerAction(period=2.0, actions=controllers))

    if record:
        bag_cmd = [
            'nice', '-n', '15', 'ros2', 'bag', 'record',
            '-o', bag_name,
            '--compression-mode', 'file', '--compression-format', 'zstd',
            '--max-bag-size', '40000000',
        ]
        if mode in ('static', 'static_lidar'):
            bag_cmd.append('-a')
        else:
            bag_cmd.extend([
                '/scan', '/drive',
                '/opp_drive', '/opp_drive2', '/opp_drive3',
                '/ego_racecar/odom', '/opp_racecar/odom',
                '/opp_racecar2/odom', '/opp_racecar3/odom',
                '/tf', '/tf_static', '/map',
                '/ego_robot_description', '/opp_robot_description',
                '/opp2_robot_description', '/opp3_robot_description',
                '/lap_count', '/lap_time', '/best_lap_time',
                '/lap_hud_markers', '/ftg_hud_marker',
                '/ftg_trajectory_marker', '/race_telemetry',
            ])
        actions.append(ExecuteProcess(cmd=bag_cmd, output=QUIET_OUT))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='static'),
        DeclareLaunchArgument('map', default_value='Sakhir_map_edited_01'),
        DeclareLaunchArgument('opp_max_speed', default_value='4.6'),
        DeclareLaunchArgument('opp_min_speed', default_value='2.5'),
        DeclareLaunchArgument('record', default_value='false'),
        DeclareLaunchArgument('bag_name', default_value='f1tenth_run_01'),
        DeclareLaunchArgument('gui', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
