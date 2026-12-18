"""Launch Gazebo, Nav2 and the grasp or delivery trial."""

from pathlib import Path
from tempfile import NamedTemporaryFile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, TimerAction, LogInfo, GroupAction)
from launch.event_handlers import OnProcessIO, OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParametersFromFile
from launch_ros.parameter_descriptions import ParameterValue


def pickup_params(repo, fast=False):
    """Use gentler motion and account for the carried object in both costmaps."""
    params = yaml.safe_load((repo/'config/nav2_params.yaml').read_text())
    params['amcl']['ros__parameters']['scan_topic'] = '/carry/scan'
    for name in ('global_costmap', 'local_costmap'):
        layer = params[name][name]['ros__parameters']
        layer['footprint'] = '[[0.33,0.21],[0.33,-0.21],[-0.25,-0.21],[-0.25,0.21]]'
        for label in ('scan', 'low_scan'):
            sensor = layer['obstacle_layer'][label]
            sensor['topic'] = '/carry' + sensor['topic']
    params['collision_monitor']['ros__parameters']['scan']['topic'] = '/carry/scan'
    controller = params['controller_server']['ros__parameters']
    controller['FollowPath'].update(desired_linear_vel=0.18, rotate_to_heading_angular_vel=0.5)
    controller['progress_checker'].update(required_movement_radius=0.15,
                                          movement_time_allowance=18.0)
    controller['general_goal_checker'].update(xy_goal_tolerance=0.09, yaw_goal_tolerance=0.14)
    if fast:
        params['bt_navigator']['ros__parameters']['default_server_timeout'] = 1000
        params['amcl']['ros__parameters'].update(
            update_min_d=.05, update_min_a=.065, max_beams=120,
            alpha1=.06, alpha2=.06, alpha3=.06, alpha4=.06,
            sigma_hit=.10, z_hit=.8, z_rand=.2)
        controller['FollowPath'].update(desired_linear_vel=.50,
                                        rotate_to_heading_angular_vel=.75)
        # Keep the goal tolerances that delivered red and green. Tighter values made
        # Nav2 circle the goal, and later checks only need 0.15 m and 0.21 rad.
    with NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as f:
        yaml.safe_dump(params, f)
        return f.name


def make_trial(blue=False, deliver_blue=False, all_three=False):
    """Start localisation and the delivery mission in stages."""
    folder = Path(__file__).resolve().parent
    repo = folder.parent
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    started = False
    lines = {}

    def start(event):
        """Wait for the course spawner to report success before starting localisation."""
        nonlocal started
        if started or not any(arg.endswith('spawn_objects.py') for arg in event.cmd):
            return
        key = event.from_stdout
        lines[key] = (lines.get(key, b'') + event.text)[-4096:]
        if b'All three objects spawned.' not in lines[key]:
            return
        started = True
        common = {'params_file': pickup_params(repo, fast=deliver_blue), 'use_sim_time': 'true',
                  'use_composition': 'False', 'autostart': 'true'}
        gate = Node(package='abhishekbot_perception', executable='wait_for_map',
                    parameters=[{'use_sim_time': True}], output='screen')
        options = {'use_sim_time': True}
        executable = 'pick_place'
        if all_three:
            options.update(deliver=True, sequence=True, all_three=True, deliver_blue=True)
        elif blue:
            executable = 'blue_pick'
            options.update(deliver_blue=deliver_blue)
        else:
            options.update(
                object_kind=LaunchConfiguration('target'),
                sequence=ParameterValue(LaunchConfiguration('sequence'), value_type=bool),
                deliver=ParameterValue(LaunchConfiguration('deliver'), value_type=bool))
        mission = Node(package='abhishekbot_perception', executable=executable,
                       parameters=[options], output='screen')

        def start_navigation(result, context):
            """Launch navigation and pickup only after the map transform advances."""
            if context.is_shutdown:
                return []
            if result.returncode:
                return [LogInfo(msg='No fresh localisation. Keeping the robot stopped.')]
            return [
                GroupAction(actions=[
                    SetParametersFromFile(str(repo/'config/navigation_heartbeat.yaml')),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(str(nav2/'launch/navigation_launch.py')),
                        launch_arguments=common.items()),
                ]),
                mission,
            ]

        return [
            Node(package='abhishekbot_perception', executable='payload_scan',
                 parameters=[{'use_sim_time': True}], output='screen'),
            RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=start_navigation)),
            GroupAction(actions=[
                SetParametersFromFile(str(repo/'config/navigation_heartbeat.yaml')),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(nav2/'launch/localization_launch.py')),
                    launch_arguments=dict(
                        common, map=str(repo/'maps/assessment_bay.yaml')).items()),
            ]),
            TimerAction(period=3.0, actions=[gate]),
        ]

    if blue:
        from runpy import run_path
        demo = run_path(str(folder / 'assessment_demo.launch.py'))
        return LaunchDescription([
            RegisterEventHandler(OnProcessIO(on_stdout=start, on_stderr=start)),
            demo['make_assessment'](blue=True),
        ])

    return LaunchDescription([
        DeclareLaunchArgument('target', default_value='small_sphere',
                              choices=['small_sphere', 'cylinder']),
        DeclareLaunchArgument('deliver', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'sequence',
            default_value=PythonExpression([
                "'true' if '", LaunchConfiguration('deliver'), "' == 'true' and '",
                LaunchConfiguration('target'), "' == 'small_sphere' else 'false'"]),
            choices=['true', 'false'],
            description='Deliver the small sphere followed by the cylinder.'),
        DeclareLaunchArgument('layout', default_value='fixed', choices=['fixed', 'random']),
        DeclareLaunchArgument('seed', default_value='-1'),
        RegisterEventHandler(OnProcessIO(on_stdout=start, on_stderr=start)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(folder/'assessment_demo.launch.py')),
            launch_arguments={name: LaunchConfiguration(name)
                              for name in ('layout', 'seed')}.items()),
    ])


def generate_launch_description():
    """Start the original red and green mission."""
    return make_trial()
