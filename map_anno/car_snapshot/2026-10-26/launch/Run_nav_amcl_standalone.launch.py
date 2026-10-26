import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    """和 Run_nav.launch.py 等价，但 map_server / amcl 用独立进程。

    背景：容器里加载 nav2_amcl 组件时，在板子负载高的时候会静默超时，
    结果 amcl 没起来、没有 map->odom，global_costmap 一直等 map 坐标系，
    nav2 卡在激活阶段。把定位改成独立进程后就不依赖组件的加载时序了。
    """
    nav2_bringup = get_package_share_directory('nav2_bringup')

    ws = '/home/bianbu/racecar/src/racecar'
    params = os.path.join(ws, 'config', 'nav_ThetaStar.yaml')
    map_yaml = os.path.join(ws, 'map', 'test_map.yaml')
    launch_dir = os.path.join(nav2_bringup, 'launch')

    return LaunchDescription([
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[params, {'yaml_filename': map_yaml, 'use_sim_time': False}],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'bond_timeout': 0.0,
                'node_names': ['map_server', 'amcl'],
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                '/home/bianbu/racecar/src/racecar/launch/navigation_launch_nobond.py'),
            launch_arguments={
                'namespace': '',
                'use_sim_time': 'false',
                'autostart': 'true',
                'params_file': params,
                # 不使用组件容器：容器里加载 7 个 nav2 组件时，板子负载一高就会
                # 静默超时（之前 AMCL 就是这样没起来的）。独立进程更稳。
                'use_composition': 'False',
                'use_respawn': 'False',
                'container_name': 'nav2_container',
                'log_level': 'info',
            }.items(),
        ),
    ])
