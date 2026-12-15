"""Localise and navigate in an already running assessment arena."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetParametersFromFile


def generate_launch_description():
    """Run Nav2 with simulation time, the saved map and the local parameters."""
    repo = Path(__file__).resolve().parent.parent
    nav2 = Path(get_package_share_directory('nav2_bringup'))

    return LaunchDescription([
        # Jazzy starts the lifecycle manager separately from the Nav2 YAML.
        SetParametersFromFile(str(repo / 'config' / 'navigation_heartbeat.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / 'launch' / 'bringup_launch.py')),
            launch_arguments={
                'map': str(repo / 'maps' / 'assessment_bay.yaml'),
                'params_file': str(repo / 'config' / 'nav2_params.yaml'),
                'use_sim_time': 'true',
                'use_composition': 'False',
            }.items(),
        )
    ])
