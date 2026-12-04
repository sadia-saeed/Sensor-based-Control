"""Two-terminal blower demo: stage:=gazebo, then stage:=controller."""
import json
import socket
from pathlib import Path
from time import time_ns

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from sta_controller.experiments import PACKAGE_SOURCE, WORKSPACE, isolated_environment, prepare_run
from sta_controller.simulation_model import read_config, scenario


def start(context):
    stage = LaunchConfiguration('stage').perform(context)
    config = read_config(PACKAGE_SOURCE)
    output = WORKSPACE/'results/blower_live'
    active = output/'active.json'
    port = config['simulation']['gazebo_port']
    with socket.socket() as connection:
        connection.settimeout(.2)
        running = connection.connect_ex(('127.0.0.1', port)) == 0
    environment = isolated_environment(config)
    actions = [SetEnvironmentVariable(key, environment[key]) for key in (
        'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'TURTLEBOT3_MODEL', 'GAZEBO_MASTER_URI',
        'GAZEBO_MODEL_DATABASE_URI', 'GAZEBO_MODEL_PATH', 'GAZEBO_PLUGIN_PATH', 'ROS_LOG_DIR')]
    if stage == 'gazebo':
        if running:
            raise RuntimeError('Demo Gazebo port is occupied; stop the previous simulation first.')
        definition = scenario(config, 'blower_live', 1100, {
            'odometry_mode': 'wheel_imu', 'imu_enabled': True,
            'blower': {'enabled': True, 'force': 2.0}})
        definition['duration'] = float(LaunchConfiguration('duration').perform(context))
        if definition['duration'] <= 0:
            raise ValueError('duration must be positive')
        run = output/str(time_ns())
        metadata = prepare_run(definition, run, config)
        active.write_text(json.dumps({'run_directory': str(run)}))
        server = ExecuteProcess(cmd=[
            'gzserver', str(run/'world.world'), '-s', 'libgazebo_ros_init.so',
            '-s', 'libgazebo_ros_factory.so', '-s', 'libgazebo_ros_force_system.so',
            '--seed', str(metadata['physics_seed']), '--ros-args', '--params-file', str(run/'gazebo.yaml')],
            output='screen')
        spawn = Node(package='gazebo_ros', executable='spawn_entity.py', arguments=[
            '-entity', 'burger', '-file', str(run/'model.sdf'), '-z', '.01', '-Y', '0'], output='screen')

        def spawned(event, context):
            if event.returncode:
                return [EmitEvent(event=Shutdown(reason='Robot spawn failed'))]
            (run/'spawn_ready').touch()
            return []

        actions += [server, RegisterEventHandler(OnProcessExit(target_action=server,
                    on_exit=[EmitEvent(event=Shutdown(reason='Gazebo stopped'))])),
                    RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawned)), spawn]
        if LaunchConfiguration('gui').perform(context).lower() == 'true':
            actions.append(ExecuteProcess(cmd=['gzclient'], output='screen'))
    elif stage == 'controller':
        if not running or not active.exists():
            raise RuntimeError('Start stage:=gazebo in terminal 1 first.')
        run = Path(json.loads(active.read_text())['run_directory'])
        if not (run/'spawn_ready').exists():
            raise RuntimeError('Robot is still spawning; retry after Gazebo is ready.')
        # A run owns exclusive CSV outputs. Restart Gazebo for another controller run.
        if (run/'actuator_encoder.csv').exists():
            raise RuntimeError('This demo was already started; restart terminal 1 for a fresh run.')
        interfaces = Node(package='sta_controller', executable='sta_simulation_interfaces',
            arguments=['--scenario', str(run/'scenario.json'), '--output', str(run)], output='screen')
        controller = Node(package='sta_controller', executable='sta_phase2_controller',
            name='sta_controller', parameters=[str(run/'controller.yaml')], output='screen')

        def check_fault(context):
            if any((run/name).exists() for name in ('interface_fault.json', 'safety_abort.json')):
                return [EmitEvent(event=Shutdown(reason='Simulation safety/interface guard'))]
            return [TimerAction(period=.2, actions=[OpaqueFunction(function=check_fault)])]

        actions += [interfaces,
            RegisterEventHandler(OnProcessExit(target_action=controller,
                on_exit=[EmitEvent(event=Shutdown(reason='Controller finished'))])),
            RegisterEventHandler(OnProcessExit(target_action=interfaces,
                on_exit=[EmitEvent(event=Shutdown(reason='Simulation interfaces stopped'))])),
            TimerAction(period=1., actions=[controller]),
            TimerAction(period=.2, actions=[OpaqueFunction(function=check_fault)])]
    else:
        raise ValueError('stage must be gazebo or controller')
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('stage', description='gazebo or controller'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('duration', default_value='78.53981633974483'),
        OpaqueFunction(function=start)])
