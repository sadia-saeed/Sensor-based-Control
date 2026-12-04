"""Direct STA tracking with native odometry; no robot connection precheck."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = str(Path(get_package_share_directory('sta_controller')) / 'config/controller_hardware.yaml')
    test_enabled = ParameterValue(PythonExpression([
        "'", LaunchConfiguration('blower_test'), "' == 'true' or '",
        LaunchConfiguration('timed_disturbance'), "' == 'true'",
    ]), value_type=bool)
    controller = Node(
        package='sta_controller', executable='sta_controller', name='sta_controller',
        output='screen', parameters=[LaunchConfiguration('config'), {
            'use_sim_time': False,
            'check_robot_connection': False,
            'go_to_start': ParameterValue(LaunchConfiguration('go_to_start'), value_type=bool),
            'disturbance_recovery': test_enabled,
            'resume_after_odom_gap': test_enabled,
            'hold_on_pose_deviation': False,
            'rejoin_on_pose_deviation': ParameterValue(LaunchConfiguration('blower_test'), value_type=bool),
            'timed_disturbance': ParameterValue(LaunchConfiguration('timed_disturbance'), value_type=bool),
            'timed_disturbance_start': ParameterValue(LaunchConfiguration('timed_disturbance_start'), value_type=float),
            'timed_disturbance_end': ParameterValue(LaunchConfiguration('timed_disturbance_end'), value_type=float),
            'timed_disturbance_linear_velocity': ParameterValue(LaunchConfiguration('timed_disturbance_linear_velocity'), value_type=float),
            'timed_disturbance_angular_velocity': ParameterValue(LaunchConfiguration('timed_disturbance_angular_velocity'), value_type=float),
            'start_x': ParameterValue(LaunchConfiguration('start_x'), value_type=float),
            'start_y': ParameterValue(LaunchConfiguration('start_y'), value_type=float),
            'start_yaw': ParameterValue(LaunchConfiguration('start_yaw'), value_type=float),
            'command_type': LaunchConfiguration('command_type'),
            'experiment_duration': ParameterValue(LaunchConfiguration('duration'), value_type=float),
            'output_directory': LaunchConfiguration('output_directory'),
            'wheel_separation': ParameterValue(LaunchConfiguration('wheel_separation'), value_type=float),
        }])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument('command_type', default_value='twist', choices=['twist', 'twist_stamped']),
        DeclareLaunchArgument('go_to_start', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('blower_test', default_value='false', choices=['true', 'false'],
                              description='Capture a nearby reference path point while moving, then continue tracking; record recovery time'),
        DeclareLaunchArgument('timed_disturbance', default_value='false', choices=['true', 'false'],
                              description='Inject one real motion command, then return without a timed wait; independent of blower_test'),
        DeclareLaunchArgument('timed_disturbance_start', default_value='40.0', description='Trigger at this reference trajectory time [s]'),
        DeclareLaunchArgument('timed_disturbance_end', default_value='42.0', description='Nominal interval end; command lasts end minus start [s]'),
        DeclareLaunchArgument('timed_disturbance_linear_velocity', default_value='0.05', description='Timed command forward speed [m/s]'),
        DeclareLaunchArgument('timed_disturbance_angular_velocity', default_value='0.4', description='Timed command turning speed [rad/s]'),
        DeclareLaunchArgument('start_x', default_value='0.5', description='Fixed trajectory start x in odom [m]'),
        DeclareLaunchArgument('start_y', default_value='0.5', description='Fixed trajectory start y in odom [m]'),
        DeclareLaunchArgument('start_yaw', default_value='0.0', description='Fixed initial tangent heading in odom [rad]'),
        DeclareLaunchArgument('duration', default_value='0.0', description='Seconds; 0 = one figure-eight period'),
        DeclareLaunchArgument('output_directory', default_value=str(Path.cwd() / 'hardware_results')),
        DeclareLaunchArgument('wheel_separation', default_value='0.16', description='Burger: 0.16; Waffle/Waffle Pi: 0.287 metres'),
        RegisterEventHandler(OnProcessExit(target_action=controller,
            on_exit=[EmitEvent(event=Shutdown(reason='STA controller exited'))])),
        controller,
    ])
