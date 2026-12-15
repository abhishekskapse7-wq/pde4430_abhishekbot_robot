"""Start a fresh assessment arena and search once the course spawner succeeds."""

from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Launch the arena for a large sphere search with an optional approach."""
    folder = Path(__file__).resolve().parent
    lines = {}
    started = False

    def start_search(event):
        """Start Nav2 and the search once the course spawner confirms success."""
        # The course spawner exits with status zero even after a failed spawn.
        # Check its success message, without reading any model coordinates.
        nonlocal started
        if started or not any(arg.endswith('spawn_objects.py') for arg in event.cmd):
            return
        key = event.from_stdout
        lines[key] = (lines.get(key, b'') + event.text)[-4096:]
        if b'All three objects spawned.' not in lines[key]:
            return
        started = True
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(folder / 'navigation.launch.py'))),
            Node(package='abhishekbot_perception', executable='search_sphere',
                 parameters=[{'use_sim_time': True, 'approach': ParameterValue(
                     LaunchConfiguration('approach'), value_type=bool)}], output='screen'),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('approach', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('layout', default_value='fixed', choices=['fixed', 'random']),
        DeclareLaunchArgument('seed', default_value='-1'),
        RegisterEventHandler(OnProcessIO(on_stdout=start_search, on_stderr=start_search)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(folder / 'assessment_demo.launch.py')),
            launch_arguments={name: LaunchConfiguration(name)
                              for name in ('layout', 'seed')}.items()),
    ])
