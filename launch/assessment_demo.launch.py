"""Start AbhishekBot and add the coursework objects after Gazebo warms up."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    LogInfo, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def wait_for_message(topic, seconds, callback):
    """Run the probe outside the launch loop so Gazebo can finish starting."""
    return ExecuteProcess(
        cmd=['timeout', '-k', '5s', seconds, 'gz', 'topic', '-e', '-t', topic, '-n', '1'],
        output='log', on_exit=callback,
    )


def after_scan(event, context):
    """Wait for the GUI camera only after the robot produces a scan."""
    if context.is_shutdown:
        return []
    if event.returncode:
        return [LogInfo(msg='No scan received. Check Gazebo is playing and the robot exists. '
                            'Objects have not been started.')]
    if LaunchConfiguration('headless', default='false').perform(context).lower() == 'true':
        return after_camera(event, context)
    return [
        LogInfo(msg='Robot scan received. Waiting for the Gazebo camera.'),
        wait_for_message('/gui/camera/pose', '45s', after_camera),
    ]


def after_camera(event, context):
    """Delay object spawning if the camera readiness check times out."""
    if context.is_shutdown:
        return []
    if event.returncode:
        status = 'Camera readiness unconfirmed. Using an extra 15 seconds before spawning.'
        delay = 15.0
    else:
        status = 'Arena ready. Adding objects in 5 seconds.'
        delay = 5.0
    course = Path(get_package_share_directory('assessment_bay'))
    objects = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(course / 'launch' / 'spawn_objects.launch.py')),
        launch_arguments={
            'layout': LaunchConfiguration('layout').perform(context),
            'seed': LaunchConfiguration('seed').perform(context),
            'clear_existing': 'false',
            'exit_when_done': 'false',
        }.items(),
    )
    return [LogInfo(msg=status), TimerAction(period=delay, actions=[objects])]


def make_assessment(blue=False):
    """Start the empty arena and robot before requesting the three objects."""
    demo = Path(__file__).resolve().with_name('teleop_demo.launch.py')
    if blue:
        from runpy import run_path
        arena = run_path(str(demo))['make_arena'](blue=True)
    else:
        arena = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(demo)),
            launch_arguments={'spawn_objects': 'false'}.items())
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('layout', default_value='fixed', choices=['fixed', 'random']),
        DeclareLaunchArgument('seed', default_value='-1'),
        GroupAction(actions=[arena]),
        LogInfo(msg='Waiting for the first robot scan before starting the objects.'),
        wait_for_message('/scan', '180s', after_scan),
    ])


def generate_launch_description():
    """Use the regular gripper unless the dedicated blue test requests forks."""
    return make_assessment()
