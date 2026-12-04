"""Explicit DUB184 force load case; target-force calibration remains required."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('sta_controller'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('baseline', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('close_on_failure', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('config', default_value=str(share/'config/makita_dub184_hardware_match.yaml')),
        DeclareLaunchArgument('output_directory', default_value=''),
        DeclareLaunchArgument('assets_directory', default_value=''),
        DeclareLaunchArgument('force_fraction', default_value='', description='Explicit point-force override: 0 to 1 of 10.9 N; default uses CAD/jet interception'),
        DeclareLaunchArgument('force_direction', default_value='',
                             description='Push direction: +x, -x, +y, -y, +x+y, +x-y, -x+y, -x-y'),
        DeclareLaunchArgument('direction_frame', default_value='', description='world or body; hardware-match config uses body'),
        DeclareLaunchArgument('application', default_value='', description='com, chassis or upper; jet aim or point-force lever arm'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/sta_gazebo_disturbance.launch.py')),
            launch_arguments={key: LaunchConfiguration(key) for key in
                              ('gui', 'baseline', 'close_on_failure', 'config', 'output_directory', 'assets_directory',
                               'force_fraction', 'force_direction', 'direction_frame', 'application')}.items())])
