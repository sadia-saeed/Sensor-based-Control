"""Hardware readiness only. Physical motion requires an interactive sta_hardware CLI."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('session', default_value='readiness'),
        DeclareLaunchArgument('results_root', default_value=str(Path.cwd()/'hardware_results')),
        DeclareLaunchArgument('config', default_value=str(Path(get_package_share_directory('sta_controller'))/'config/controller_hardware.yaml')),
        ExecuteProcess(cmd=['ros2','run','sta_controller','sta_hardware','check',
            '--session',LaunchConfiguration('session'),'--results-root',LaunchConfiguration('results_root'),
            '--config',LaunchConfiguration('config')],output='screen')])
