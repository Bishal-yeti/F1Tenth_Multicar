# MIT License

# Copyright (c) 2020 Hongrui Zheng

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os
import yaml

def resolve_map_path(raw_map_path: str) -> str:
    """Resolve map_path portably across any username or workspace location."""
    expanded = os.path.expanduser(raw_map_path)
    if os.path.exists(expanded + '.yaml'):
        return expanded
    map_name = os.path.basename(expanded.rstrip('/'))
    share_path = os.path.join(get_package_share_directory('f1tenth_gym_ros'), 'maps', map_name)
    if os.path.exists(share_path + '.yaml'):
        return share_path
    return expanded


def resolve_rviz_config() -> str:
    """Prefer source gym_bridge.rviz so camera/view updates apply immediately without rebuild."""
    share_dir = get_package_share_directory('f1tenth_gym_ros')
    ws_root = os.path.abspath(os.path.join(share_dir, '..', '..', '..', '..'))
    src_rviz = os.path.join(ws_root, 'src', 'f1tenth_gym_ros', 'launch', 'gym_bridge.rviz')
    if os.path.exists(src_rviz):
        return src_rviz
    return os.path.join(share_dir, 'launch', 'gym_bridge.rviz')


def get_rviz_wsl_env() -> dict:
    """On WSL2, force Mesa llvmpipe software rasterizer to prevent d3d12 black map textures."""
    is_wsl = os.path.exists('/mnt/wslg')
    if not is_wsl and os.path.exists('/proc/version'):
        try:
            is_wsl = 'microsoft' in open('/proc/version', 'r').read().lower()
        except Exception:
            pass
    if is_wsl:
        return {'LIBGL_ALWAYS_SOFTWARE': '1', 'GALLIUM_DRIVER': 'llvmpipe'}
    return {}


def _launch_setup(context, *args, **kwargs):
    share_dir = get_package_share_directory('f1tenth_gym_ros')
    config = os.path.join(share_dir, 'config', 'sim.yaml')
    config_dict = yaml.safe_load(open(config, 'r'))
    num_agent = int(LaunchConfiguration('num_agent').perform(context))
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    has_opp = num_agent > 1
    resolved_map_path = resolve_map_path(config_dict['bridge']['ros__parameters']['map_path'])

    actions = []
    if gui:
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            arguments=['-d', resolve_rviz_config()],
            additional_env=get_rviz_wsl_env()
        ))

    actions.append(Node(
        package='f1tenth_gym_ros',
        executable='gym_bridge',
        name='bridge',
        parameters=[config, {'map_path': resolved_map_path, 'num_agent': num_agent}]
    ))
    actions.append(Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{'use_sim_time': False},
                    {'autostart': True},
                    {'node_names': ['map_server']}]
    ))
    actions.append(Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[{'yaml_filename': resolved_map_path + '.yaml'},
                    {'topic': 'map'},
                    {'frame_id': 'map'},
                    {'output': 'screen'},
                    {'use_sim_time': False}]
    ))
    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='ego_robot_state_publisher',
        parameters=[{'robot_description': Command(['xacro ', os.path.join(share_dir, 'launch', 'ego_racecar.xacro')])}],
        remappings=[('/robot_description', 'ego_robot_description')]
    ))
    if has_opp:
        actions.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='opp_robot_state_publisher',
            parameters=[{'robot_description': Command(['xacro ', os.path.join(share_dir, 'launch', 'opp_racecar.xacro')])}],
            remappings=[('/robot_description', 'opp_robot_description')]
        ))
    if num_agent >= 3:
        actions.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='opp2_robot_state_publisher',
            parameters=[{'robot_description': Command(['xacro ', os.path.join(share_dir, 'launch', 'opp_racecar2.xacro')])}],
            remappings=[('/robot_description', 'opp2_robot_description')]
        ))
    if num_agent >= 4:
        actions.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='opp3_robot_state_publisher',
            parameters=[{'robot_description': Command(['xacro ', os.path.join(share_dir, 'launch', 'opp_racecar3.xacro')])}],
            remappings=[('/robot_description', 'opp3_robot_description')]
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'num_agent',
            default_value='1',
            description='Number of vehicles (default 1 for 2-terminal workflow; pass 4 for multi-agent)'
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Launch RViz2 (true/false)'
        ),
        OpaqueFunction(function=_launch_setup),
    ])