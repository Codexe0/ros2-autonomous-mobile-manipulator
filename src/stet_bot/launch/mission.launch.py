"""Run the three stages under one owner so Ctrl+C stops them in reverse order."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackagePrefix


def generate_launch_description():
    runner = PathJoinSubstitution([FindPackagePrefix('stet_bot'), 'lib', 'stet_bot', 'supervise'])
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        ExecuteProcess(cmd=[runner, LaunchConfiguration('gui')], output='screen',
                       sigterm_timeout='75', sigkill_timeout='15')
    ])
