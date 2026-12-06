from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('perception_sim'))
    multiroom = EqualsSubstitution(LaunchConfiguration('environment'), 'b')
    expanded = EqualsSubstitution(LaunchConfiguration('environment'), 'b14')

    def layout(folder, a, b):
        return IfElseSubstitution(expanded, str(share / folder / b.replace('multiroom', 'multiroom14')),
                                  IfElseSubstitution(multiroom, str(share / folder / b),
                                                     str(share / folder / a)))

    return LaunchDescription([
        DeclareLaunchArgument('environment', default_value='a', choices=['a', 'b', 'b14']),
        DeclareLaunchArgument('target', default_value='none',
                              description='Simulator-only scenario: floor, behind, table, under_sofa or none'),
        DeclareLaunchArgument('start', default_value='default'),
        DeclareLaunchArgument('policy', default_value='nbv', choices=['fixed', 'nearest', 'nbv']),
        DeclareLaunchArgument('max_views', default_value='6'),
        DeclareLaunchArgument('max_seconds', default_value='160.0'),
        DeclareLaunchArgument('travel_weight', default_value='.012'),
        DeclareLaunchArgument('turn_equivalent', default_value='.20'),
        DeclareLaunchArgument('outside_prior', default_value='.15'),
        DeclareLaunchArgument('detection_peak', default_value='.82'),
        DeclareLaunchArgument('detection_full_range', default_value='.85'),
        DeclareLaunchArgument('detection_max_range', default_value='2.40'),
        DeclareLaunchArgument('detection_min_pixels', default_value='2.0'),
        DeclareLaunchArgument('detection_full_pixels', default_value='12.0'),
        DeclareLaunchArgument('observe', default_value='true',
                              description='Disable the RGB-D observer for missing-stream verification'),
        DeclareLaunchArgument('decision_log', default_value='',
                              description='New JSONL file; empty creates a unique /tmp file'),
        DeclareLaunchArgument('target_seed', default_value=''),
        DeclareLaunchArgument('target_room', default_value=''),
        DeclareLaunchArgument('target_region', default_value='any'),
        DeclareLaunchArgument('clutter_seed', default_value='0'),
        DeclareLaunchArgument('clutter_level', default_value='0'),
        DeclareLaunchArgument('blocked_door', default_value='false'),
        DeclareLaunchArgument('fixed_coverage', default_value='false'),
        DeclareLaunchArgument('update_belief', default_value='true'),
        DeclareLaunchArgument('live_constraints', default_value='true'),
        DeclareLaunchArgument('goal_timeout', default_value='85.0'),
        DeclareLaunchArgument('contact_audit', default_value='false'),
        DeclareLaunchArgument('opportunistic_detection', default_value='true'),
        DeclareLaunchArgument('visible_replan_history', default_value='5'),
        DeclareLaunchArgument('adaptive_event_log', default_value=''),
        DeclareLaunchArgument('adaptive_replan', default_value='true'),
        DeclareLaunchArgument('live_navigation', default_value='false'),
        DeclareLaunchArgument('recover_live', default_value='false'),
        DeclareLaunchArgument('presentation', default_value='false'),
        DeclareLaunchArgument('sim_seconds', default_value='0.0'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'residential_navigation.launch.py')),
            launch_arguments={
                'environment': LaunchConfiguration('environment'),
                'target': LaunchConfiguration('target'),
                'target_seed': LaunchConfiguration('target_seed'),
                'target_room': LaunchConfiguration('target_room'),
                'target_region': LaunchConfiguration('target_region'),
                'clutter_seed': LaunchConfiguration('clutter_seed'),
                'clutter_level': LaunchConfiguration('clutter_level'),
                'blocked_door': LaunchConfiguration('blocked_door'),
                'start': LaunchConfiguration('start'),
                'gui': LaunchConfiguration('gui'),
                'rviz': 'false',
                'observe': LaunchConfiguration('observe'),
                'contact_audit': LaunchConfiguration('contact_audit'),
                'live_navigation': LaunchConfiguration('live_navigation'),
                'visible_replan_history': LaunchConfiguration('visible_replan_history'),
                'adaptive_event_log': LaunchConfiguration('adaptive_event_log'),
                'adaptive_replan': LaunchConfiguration('adaptive_replan'),
                'goal_timeout': LaunchConfiguration('goal_timeout'),
            }.items(),
        )]),
        Node(
            package='perception_sim', executable='residential_active_search', output='screen',
            parameters=[{
                'static_world': layout('worlds', 'enhanced_residential.sdf', 'multiroom_residential.sdf'),
                'collision_map': layout('maps', 'enhanced_residential.yaml', 'multiroom_collision.yaml'),
                'lidar_prior': layout('maps', 'enhanced_lidar_slice.yaml', 'multiroom_lidar_slice.yaml'),
                'policy': LaunchConfiguration('policy'),
                'candidate_spacing': ParameterValue(IfElseSubstitution(expanded, '.85', '.65'), value_type=float),
                'decision_log': ParameterValue(LaunchConfiguration('decision_log'), value_type=str),
                'max_views': ParameterValue(LaunchConfiguration('max_views'), value_type=int),
                'max_seconds': ParameterValue(LaunchConfiguration('max_seconds'), value_type=float),
                'travel_weight': ParameterValue(LaunchConfiguration('travel_weight'), value_type=float),
                'turn_equivalent': ParameterValue(LaunchConfiguration('turn_equivalent'), value_type=float),
                **{name: ParameterValue(LaunchConfiguration(name), value_type=float)
                   for name in ('outside_prior', 'detection_peak', 'detection_full_range',
                                'detection_max_range', 'detection_min_pixels', 'detection_full_pixels')},
                'fixed_coverage': ParameterValue(LaunchConfiguration('fixed_coverage'), value_type=bool),
                'update_belief': ParameterValue(LaunchConfiguration('update_belief'), value_type=bool),
                'live_constraints': ParameterValue(LaunchConfiguration('live_constraints'), value_type=bool),
                'opportunistic_detection': ParameterValue(LaunchConfiguration('opportunistic_detection'), value_type=bool),
                'live_navigation': ParameterValue(LaunchConfiguration('live_navigation'), value_type=bool),
                'goal_timeout_sec': ParameterValue(LaunchConfiguration('goal_timeout'), value_type=float),
                'recover_live': ParameterValue(LaunchConfiguration('recover_live'), value_type=bool),
                'sim_seconds': ParameterValue(LaunchConfiguration('sim_seconds'), value_type=float),
                'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
            }],
        ),
        Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', IfElseSubstitution(
                expanded, str(share / 'config' / 'multiroom14_residential.rviz'), IfElseSubstitution(
                    multiroom, str(share / 'config' / 'multiroom_residential.rviz'), IfElseSubstitution(
                        LaunchConfiguration('presentation'), str(share / 'config' / 'residential_demo.rviz'),
                        str(share / 'config' / 'residential_active_search.rviz'))))],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
