from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('perception_sim'))
    world = str(share / 'worlds' / 'arena.sdf')
    gazebo = ['gz', 'sim', '-r', '-v', '3']
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        ExecuteProcess(
            cmd=[*gazebo, world], output='screen', condition=IfCondition(gui),
            on_exit=Shutdown(reason='Gazebo exited'),
        ),
        ExecuteProcess(
            cmd=[*gazebo, '-s', '--headless-rendering', world],
            output='screen', condition=UnlessCondition(gui),
            on_exit=Shutdown(reason='Gazebo server exited'),
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            parameters=[{'config_file': str(share / 'config' / 'bridge.yaml')}],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--z', '0.16', '--frame-id', 'base_link',
                       '--child-frame-id', 'lidar_link'],
        ),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', str(share / 'config' / 'arena.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
