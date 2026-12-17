"""Launch a live mapping demo or the saved-map delivery mission."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackagePrefix


def generate_launch_description():
    runner = PathJoinSubstitution([FindPackagePrefix('stet_bot'), 'lib', 'stet_bot', 'supervise'])
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='navigation', choices=['slam', 'navigation']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        ExecuteProcess(cmd=[runner, LaunchConfiguration('gui'), LaunchConfiguration('mode')], output='screen',
                       sigterm_timeout='150', sigkill_timeout='15')
    ])
