"""Run the installed chassis stack with both ordinary command inputs isolated."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap


def generate_launch_description():
    base = os.path.join(get_package_share_directory('racecar'), 'launch', 'Run_car.launch.py')
    return LaunchDescription([
        SetRemap(src='/teleop_cmd_vel', dst='/competition/disabled'),
        SetRemap(src='/car_cmd_vel', dst='/competition/drive'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(base)),
    ])
