"""One-command isolated Gazebo test: sustained wrench and forward path recovery."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration


def start(context):
    command = ['ros2', 'run', 'sta_controller', 'sta_gazebo_disturbance',
               '--config', LaunchConfiguration('config').perform(context)]
    for option in ('gui', 'baseline', 'close_on_failure'):
        if LaunchConfiguration(option).perform(context).lower() == 'true':
            command.append('--'+option.replace('_', '-'))
    for option in ('output_directory', 'assets_directory', 'force_fraction', 'force_direction',
                   'direction_frame', 'application'):
        value = LaunchConfiguration(option).perform(context)
        if value:
            command.append('--'+option.replace('_', '-')+'='+value)
    process = ExecuteProcess(cmd=command, output='screen')
    return [RegisterEventHandler(OnProcessExit(target_action=process,
                on_exit=[EmitEvent(event=Shutdown(reason='Gazebo disturbance trial finished'))])), process]


def generate_launch_description():
    share = Path(get_package_share_directory('sta_controller'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('baseline', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('close_on_failure', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('config', default_value=str(share/'config/gazebo_disturbance.yaml')),
        DeclareLaunchArgument('output_directory', default_value=''),
        DeclareLaunchArgument('assets_directory', default_value=''),
        DeclareLaunchArgument('force_fraction', default_value=''),
        DeclareLaunchArgument('force_direction', default_value=''),
        DeclareLaunchArgument('direction_frame', default_value=''),
        DeclareLaunchArgument('application', default_value=''),
        OpaqueFunction(function=start)])
