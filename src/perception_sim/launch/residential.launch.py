from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('perception_sim'))
    world = LaunchConfiguration('world')
    config = share / 'config'
    gazebo = ['gz', 'sim', '-r', '-v', '3']
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(share / 'worlds' / 'residential.sdf')),
        DeclareLaunchArgument('gui_config', default_value=str(config / 'residential.config')),
        DeclareLaunchArgument('rviz_config', default_value=str(config / 'residential.rviz')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        ExecuteProcess(
            cmd=[*gazebo, '--gui-config', LaunchConfiguration('gui_config'), world],
            output='screen', condition=IfCondition(gui),
            on_exit=Shutdown(reason='Gazebo exited'),
        ),
        ExecuteProcess(
            cmd=[*gazebo, '-s', '--headless-rendering', world],
            output='screen', condition=UnlessCondition(gui),
            on_exit=Shutdown(reason='Gazebo server exited'),
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            parameters=[{'config_file': str(config / 'bridge.yaml')}],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--z', '0.16', '--frame-id', 'base_link',
                       '--child-frame-id', 'lidar_link'],
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            name='rgbd_bridge', output='screen',
            parameters=[{'config_file': str(config / 'rgbd_bridge.yaml')}],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--x', '0.18', '--z', '0.26', '--pitch', '0.1745329252',
                       '--frame-id', 'base_link', '--child-frame-id', 'rgbd_link'],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--roll', '-1.57079632679', '--yaw', '-1.57079632679',
                       '--frame-id', 'rgbd_link', '--child-frame-id', 'rgbd_optical_frame'],
        ),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
