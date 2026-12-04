"""Humble/Gazebo Classic: reuse installed world, SDF, URDF, and gazebo_ros launch."""
import os
from pathlib import Path
import socket
from urllib.parse import urlparse

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch(context):
    value = lambda name: LaunchConfiguration(name).perform(context)
    reuse = value('reuse_simulation').lower() == 'true'
    blower = value('blower').lower() == 'true'
    controller = Node(
        package='sta_controller', executable='sta_phase2_controller' if blower else 'sta_controller', name='sta_controller',
        output='screen', parameters=[value('params_file'), {
            'use_sim_time': True, 'output_directory': value('output_directory'),
            'experiment_duration': float(value('duration'))}])
    if reuse:
        # The node gates all nonzero output on odometry, clock, and a command subscriber.
        if not blower:
            return [controller]
        fan = Node(package='sta_controller', executable='sta_blower', output='screen', parameters=[{
            'use_sim_time': True, 'force': float(value('blower_force')),
            'start': float(value('blower_start')), 'duration': float(value('blower_duration')),
            'link': value('blower_link'), 'output_directory': value('output_directory')}])
        return [RegisterEventHandler(OnProcessExit(target_action=controller,
                    on_exit=[EmitEvent(event=Shutdown(reason='Controller stopped'))])),
                RegisterEventHandler(OnProcessExit(target_action=fan,
                    on_exit=[EmitEvent(event=Shutdown(reason='Blower stopped'))])), fan, controller]
    if blower:
        raise RuntimeError('Use blower:=true with reuse_simulation:=true and the original TurtleBot3 empty_world launch')
    model = value('model')
    if model not in ('burger', 'waffle', 'waffle_pi'):
        raise RuntimeError('Select an existing standard TurtleBot3 model')
    if model != 'burger' and Path(value('params_file')).resolve() == Path(
            get_package_share_directory('sta_controller'), 'config', 'controller.yaml').resolve():
        raise RuntimeError('Default limits were verified for Burger. Supply params_file for other models.')
    master = urlparse(os.environ.get('GAZEBO_MASTER_URI', 'http://127.0.0.1:11345'))
    try:
        connection = socket.create_connection((master.hostname, master.port or 11345), timeout=0.3)
    except OSError:
        pass
    else:
        connection.close()
        raise RuntimeError('Gazebo master already active. Use reuse_simulation:=true or another master port.')
    tb = Path(get_package_share_directory('turtlebot3_gazebo'))
    gz = Path(get_package_share_directory('gazebo_ros'))
    server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gz/'launch'/'gzserver.launch.py')),
        launch_arguments={'world': str(tb/'worlds'/'empty_world.world'),
                          'params_file': str(Path(get_package_share_directory('sta_controller'))/'config'/'gazebo.yaml'),
                          'force_system': 'false', 'server_required': 'true'}.items())
    client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gz/'launch'/'gzclient.launch.py')),
        condition=IfCondition(LaunchConfiguration('gui')))
    # Installed upstream RSP launch builds frame_prefix='/' for empty prefix,
    # whereas the drive publishes 'odom' -> 'base_footprint'. Read its URDF
    # directly without that prefix; no robot-description files are changed.
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'use_sim_time': True,
                            'robot_description': (tb/'urdf'/f'turtlebot3_{model}.urdf').read_text()}])
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-entity', model, '-file', str(tb/'models'/f'turtlebot3_{model}'/'model.sdf'),
                            '-x', '0.0', '-y', '0.0', '-z', '0.01'])
    def after_spawn(event, context):
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason='Robot spawn failed'))]
        return [controller]
    return [server, client, rsp,
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn)), spawn]


def generate_launch_description():
    share = Path(get_package_share_directory('sta_controller'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('reuse_simulation', default_value='false'),
        DeclareLaunchArgument('blower', default_value='false'),
        DeclareLaunchArgument('blower_force', default_value='2.0'),
        DeclareLaunchArgument('blower_start', default_value='20.0'),
        DeclareLaunchArgument('blower_duration', default_value='5.0'),
        DeclareLaunchArgument('blower_link', default_value='burger::base_link'),
        DeclareLaunchArgument('model', default_value=os.environ.get('TURTLEBOT3_MODEL', 'burger')),
        DeclareLaunchArgument('params_file', default_value=str(share/'config'/'controller.yaml')),
        DeclareLaunchArgument('output_directory', default_value=str(Path.home()/'.ros'/'sta_controller')),
        DeclareLaunchArgument('duration', default_value='0.0',
                              description='Simulation seconds; 0 means one reference period'),
        OpaqueFunction(function=_launch),
    ])
