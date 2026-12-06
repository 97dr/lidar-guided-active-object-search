from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from perception_sim.residential_target import ENHANCED_PRESETS, generate


STARTS = {
    'default': None,
    'table_view': '-0.56 1.29 0.14 0 0 3.141592653589793',
    'kitchen_view': '2.15 -0.08 0.14 0 0 1.5707963267948966',
    'sofa_view': '-1.82 1.79 0.14 0 0 3.141592653589793',
}


def configure(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('perception_sim'))
    start = arg('start')
    if start not in STARTS:
        raise ValueError(f'Unknown start {start!r}. Choose from {", ".join(STARTS)}')
    directory = TemporaryDirectory(prefix='enhanced_residential_')
    world = Path(directory.name) / 'apartment.sdf'
    generate(share / 'worlds' / 'enhanced_residential.sdf',
             share / 'models' / 'television_remote' / 'model.sdf',
             world, arg('target'), arg('target_yaw'),
             IfCondition(LaunchConfiguration('marked')).evaluate(context),
             presets=ENHANCED_PRESETS, rover_pose=STARTS[start])

    return [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(share / 'models')),
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: directory.cleanup()),
        ])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'residential.launch.py')),
            launch_arguments={
                'world': str(world),
                'gui_config': str(share / 'config' / 'enhanced_residential.config'),
                'rviz_config': str(share / 'config' / 'enhanced_residential.rviz'),
                'gui': LaunchConfiguration('gui'),
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),
        Node(package='perception_sim', executable='target_observer', output='screen',
             parameters=[{'presentation': True}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('target', default_value='floor',
                              description='floor, table, behind, under_sofa, none, or x,y,z,yaw_deg'),
        DeclareLaunchArgument('target_yaw', default_value=''),
        DeclareLaunchArgument('start', default_value='default',
                              description='default, table_view, sofa_view, or kitchen_view'),
        DeclareLaunchArgument('marked', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=configure),
    ])
