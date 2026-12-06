"""Environment B entry point. Environment A retains its existing launch defaults."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('perception_sim'))
    defaults = {'environment': 'b14', 'target': 'living_floor', 'policy': 'nbv', 'max_views': '16',
                'max_seconds': '300.0', 'sim_seconds': '130.0', 'travel_weight': '.012',
                'gui': 'true', 'rviz': 'true', 'autostart': 'true', 'decision_log': '',
                'target_seed': '', 'target_room': '', 'target_region': 'any', 'clutter_level': '0',
                'clutter_seed': '0', 'blocked_door': 'false', 'update_belief': 'true', 'fixed_coverage': 'false',
                'live_constraints': 'true', 'recover_live': 'false'}
    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/residential_active_search.launch.py')),
            launch_arguments={key: LaunchConfiguration(key) for key in defaults}.items(),
        ),
    ])
