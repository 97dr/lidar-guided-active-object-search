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

from perception_sim import multiroom_scenarios
from perception_sim.residential_target import ENHANCED_PRESETS, generate


STARTS = {
    'default': (0.,0.,0.),
    'kitchen_view': (2.15,-.08,1.5707963267948966),
    'table_view': (-.56,1.29,3.141592653589793),
}


def configure(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('perception_sim'))
    environment = arg('environment')
    multiroom = environment != 'a'
    starts = multiroom_scenarios.STARTS if multiroom else STARTS
    if arg('start') not in starts:
        raise ValueError(f'Choose start from {", ".join(starts)}')
    initial = starts[arg('start')]
    canonical = 'multiroom_residential' if multiroom else 'enhanced_residential'
    collision = 'multiroom_collision' if multiroom else 'enhanced_residential'
    lidar = 'multiroom_lidar_slice' if multiroom else 'enhanced_lidar_slice'
    presets = multiroom_scenarios.TARGETS if multiroom else ENHANCED_PRESETS
    bounds = (4.86, 3.86) if multiroom else (3.69, 3.09)
    if environment == 'b14':
        canonical = 'multiroom14_residential'
        collision, lidar = 'multiroom14_collision', 'multiroom14_lidar_slice'
        presets, bounds = multiroom_scenarios.TARGETS_14, (6.86, 4.86)
    x,y,yaw = initial
    directory = TemporaryDirectory(prefix='residential_navigation_')
    world = Path(directory.name)/'apartment.sdf'
    target = arg('target')
    clutter_level = int(arg('clutter_level'))
    clutter_seed = int(arg('clutter_seed'))
    target_seed = arg('target_seed')
    blocked = arg('blocked_door') == 'true'
    if clutter_level not in range(4):
        raise ValueError('Clutter level must be 0 through 3')
    objects = []
    if clutter_level or target_seed or blocked:
        if environment != 'b14':
            raise ValueError('Randomized scenarios require Environment B14')
        from perception_sim.randomized_apartment import Scene, sample_clutter, sample_target
        scene = Scene.load(share/'worlds'/f'{canonical}.sdf')
        objects, lower, upper = sample_clutter(scene, clutter_seed, (0, 3, 7, 12)[clutter_level], blocked)
        if target_seed:
            if target != 'random':
                raise ValueError('Use target:=random with target_seed')
            target = sample_target(scene, int(target_seed), lower, upper,
                                   arg('target_room'), arg('target_region'))
    generate(share/'worlds'/f'{canonical}.sdf',
             share/'models/television_remote/model.sdf',world,target,'',
             True,presets=presets,bounds=bounds,rover_pose=f'{x} {y} 0.14 0 0 {yaw}')
    if objects:
        from perception_sim.randomized_apartment import append_clutter
        append_clutter(world, objects)
    if arg('contact_audit') == 'true':
        import xml.etree.ElementTree as ET
        tree = ET.parse(world)
        apartment = tree.getroot().find('world')
        ET.SubElement(apartment, 'plugin', filename='gz-sim-contact-system',
                      name='gz::sim::systems::Contact')
        rover = apartment.find("model[@name='rover']")
        for link in rover.findall('link'):
            for collider in link.findall('collision'):
                name = link.get('name') + '_' + collider.get('name')
                sensor = ET.SubElement(link, 'sensor', name='audit_' + name, type='contact')
                ET.SubElement(sensor, 'topic').text = '/evaluation/contact/' + name
                ET.SubElement(sensor, 'always_on').text = 'true'
                ET.SubElement(ET.SubElement(sensor, 'contact'), 'collision').text = collider.get('name')
        tree.write(world, encoding='utf-8', xml_declaration=True)
    return [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',str(share/'models')),
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: directory.cleanup()),
        ])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share/'launch/residential.launch.py')),
            launch_arguments={
                'world':str(world),'gui_config':str(share/'config'/f'{canonical}.config'),
                'rviz_config':str(share/'config/residential_navigation.rviz'),
                'gui':LaunchConfiguration('gui'),'rviz':LaunchConfiguration('rviz'),
            }.items(),
        ),
        Node(package='perception_sim',executable='target_observer',output='screen',
             parameters=[{'presentation':True}],condition=IfCondition(LaunchConfiguration('observe'))),
        Node(package='perception_sim',executable='residential_navigator',output='screen',
             parameters=[{'map_file':str(share/'maps'/f'{collision}.yaml'),
                          'lidar_map_file':str(share/'maps'/f'{lidar}.yaml'),
                          'live_navigation':arg('live_navigation') == 'true',
                          'visible_replan_history': int(arg('visible_replan_history')),
                          'adaptive_event_log': arg('adaptive_event_log'),
                          'adaptive_replan':arg('adaptive_replan') == 'true', 'initial_pose':list(initial),'goal_timeout_sec':float(arg('goal_timeout'))}],
             remappings=[('/scan',arg('navigation_scan_topic'))]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('environment', default_value='a', choices=['a', 'b', 'b14']),
        DeclareLaunchArgument('target',default_value='none'),
        DeclareLaunchArgument('target_seed', default_value=''),
        DeclareLaunchArgument('target_room', default_value=''),
        DeclareLaunchArgument('target_region', default_value='any',
                              choices=['any', 'floor', 'surface', 'under', 'adjacent']),
        DeclareLaunchArgument('clutter_seed', default_value='0'),
        DeclareLaunchArgument('clutter_level', default_value='0'),
        DeclareLaunchArgument('blocked_door', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start',default_value='default'),
        DeclareLaunchArgument('gui',default_value='true'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('contact_audit', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('visible_replan_history', default_value='5'),
        DeclareLaunchArgument('adaptive_event_log', default_value=''),
        DeclareLaunchArgument('adaptive_replan', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('live_navigation', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('observe',default_value='true'),
        DeclareLaunchArgument('goal_timeout',default_value='85.0'),
        DeclareLaunchArgument('navigation_scan_topic',default_value='/scan',
                              description='Optional alternate navigation scan input for safety tests'),
        OpaqueFunction(function=configure),
    ])
