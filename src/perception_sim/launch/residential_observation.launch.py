from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from perception_sim.residential_target import generate


def configure(context):
    share = Path(get_package_share_directory('perception_sim'))
    directory = TemporaryDirectory(prefix='residential_observation_')
    world = Path(directory.name) / 'residential.sdf'
    generate(share / 'worlds' / 'residential.sdf',
             share / 'models' / 'television_remote' / 'model.sdf', world,
             LaunchConfiguration('target').perform(context),
             LaunchConfiguration('target_yaw').perform(context),
             IfCondition(LaunchConfiguration('marked')).evaluate(context))
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: directory.cleanup()),
        ])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'residential.launch.py')),
            launch_arguments={'world': str(world),
                              'rviz_config': str(share / 'config' / 'residential_observation.rviz'),
                              'gui': LaunchConfiguration('gui'),
                              'rviz': LaunchConfiguration('rviz')}.items(),
        ),
        Node(package='perception_sim', executable='target_observer', output='screen',
             condition=IfCondition(LaunchConfiguration('observe'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('target', default_value='floor',
                              description='floor, table, behind, under_sofa, none, or x,y,z,yaw_deg'),
        DeclareLaunchArgument('target_yaw', default_value='',
                              description='Optional yaw override in degrees'),
        DeclareLaunchArgument('marked', default_value='true'),
        DeclareLaunchArgument('observe', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=configure),
    ])
