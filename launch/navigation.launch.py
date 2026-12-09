from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    repo = Path(__file__).resolve().parent.parent
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    course = Path(get_package_share_directory('pushbot_navigation'))

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / 'launch' / 'bringup_launch.py')),
            launch_arguments={
                'map': str(repo / 'maps' / 'assessment_bay.yaml'),
                'params_file': str(course / 'config' / 'nav2_params.yaml'),
                'use_sim_time': 'true',
                'use_composition': 'False',
            }.items(),
        )
    ])
