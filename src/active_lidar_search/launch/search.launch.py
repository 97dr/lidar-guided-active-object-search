from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from active_lidar_search.scenario import generate


def configure(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    baseline = Path(get_package_share_directory('perception_sim'))
    share = Path(get_package_share_directory('active_lidar_search'))
    directory = tempfile.TemporaryDirectory(prefix='lidar_search_')
    world = Path(directory.name) / 'arena.sdf'
    seed = int(arg('seed'))
    noise = float(arg('noise'))
    if not 0 <= noise <= 0.05:
        raise ValueError('noise must be between 0 and 0.05 metres')
    generate(baseline / 'worlds' / 'arena.sdf', world, arg('layout'), arg('target'), seed, noise)
    presentation = IfCondition(LaunchConfiguration('presentation')).evaluate(context)
    command = ['gz', 'sim', '-r', '-v', '2', '--seed', str(seed)]
    search_params = {'max_viewpoints': ParameterValue(
        LaunchConfiguration('max_viewpoints'), value_type=int)}
    if presentation:
        from active_lidar_search.presentation_scene import style_world
        speed, hold = float(arg('demo_speed')), float(arg('demo_hold'))
        if not (0.25 <= speed <= 1.0 and 0.0 <= hold <= 10.0):
            raise ValueError('demo_speed must be 0.25–1.0 and demo_hold must be 0–10 seconds')
        style_world(world)
        search_params.update(demo_speed=speed, demo_hold=hold)
    if not IfCondition(LaunchConfiguration('gui')).evaluate(context):
        command += ['-s', '--headless-rendering']
    elif presentation:
        command += ['--gui-config', str(share / 'config' / 'presentation.config')]
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: directory.cleanup()),
        ])),
        ExecuteProcess(cmd=[*command, str(world)], output='screen',
                       on_exit=Shutdown(reason='Gazebo exited')),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': str(baseline / 'config' / 'bridge.yaml')}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--z', '0.16', '--frame-id', 'base_link',
                        '--child-frame-id', 'lidar_link']),
        Node(package='active_lidar_search', executable='presentation_search' if presentation
             else 'search', output='screen', parameters=[search_params]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', str(share / 'config' / ('presentation.rviz' if presentation else 'search.rviz'))],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('target', default_value='2.0,0.0', description='X,Y or random'),
        DeclareLaunchArgument('layout', default_value='occluded',
                              description='occluded, open, cluttered or JSON file'),
        DeclareLaunchArgument('seed', default_value='7'),
        DeclareLaunchArgument('noise', default_value='0.0', description='LiDAR Gaussian sigma (m)'),
        DeclareLaunchArgument('max_viewpoints', default_value='12'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('presentation', default_value='false'),
        DeclareLaunchArgument('demo_speed', default_value='0.55'),
        DeclareLaunchArgument('demo_hold', default_value='1.5'),
        OpaqueFunction(function=configure),
    ])
