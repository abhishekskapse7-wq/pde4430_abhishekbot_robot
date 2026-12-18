"""Spawn the trial robot and start the selected ros2_control controllers."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo, RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def make_arena(fork_test=False, blue=False):
    """Give Gazebo and the state publisher exactly the same expanded URDF."""
    repo = Path(__file__).resolve().parent.parent
    arena = Path(get_package_share_directory('assessment_bay'))
    config = str(repo / 'config/controllers.yaml')
    extra = []
    if fork_test or blue:
        import tempfile
        import yaml
        params = yaml.safe_load(Path(config).read_text())
        params['controller_manager']['ros__parameters']['fork_controller'] = {
            'type': 'joint_trajectory_controller/JointTrajectoryController'}
        rails = [f'{side}_rail_{i}_joint' for side in ('left', 'right') for i in range(1, 4)]
        # Effort with a PID loop, as for the jaws and lift. Position commands left the
        # slides at 0 in the slow simulation although the controller accepted them.
        params['fork_controller'] = {'ros__parameters': {
            'use_sim_time': True,
            'joints': rails,
            'command_interfaces': ['effort'],
            'state_interfaces': ['position', 'velocity'],
            'interpolate_from_desired_state': True,
            'gains': {j: {'p': 600.0, 'i': 40.0, 'd': 15.0, 'i_clamp_max': 5.0,
                          'i_clamp_min': -5.0, 'u_clamp_max': 18.0, 'u_clamp_min': -18.0}
                      for j in rails}}}
        with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as tmp:
            yaml.safe_dump(params, tmp)
            config = tmp.name
        extra = ['fork_controller']
    model = xacro.process_file(
        str(repo / 'urdf/pde4430_mobile_robot.urdf.xacro'),
        mappings={'controllers': config, 'forks': str(fork_test or blue).lower()},
    ).toxml()
    clock = {'use_sim_time': True}
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', 'assessment_bay', '-name', 'abhishekbot',
                   '-topic', '/robot_description', '-x', '0', '-y', '-2.6',
                   '-z', '0.05', '-Y', '1.5708'],
    )
    controllers = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', 'wheel_controller',
                   'jaw_controller', 'lift_controller', *extra, '--activate-as-group',
                   '--param-file', config, '--controller-manager-timeout', '180',
                   '--service-call-timeout', '60', '--switch-timeout', '60'],
    )

    def after_spawn(event, context):
        """Start the controller group after robot creation succeeds."""
        if context.is_shutdown:
            return []
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason='Robot creation failed.'))]
        return [controllers]

    def after_controllers(event, context):
        """Enable gripper commands and the optional test after controller activation."""
        if context.is_shutdown:
            return []
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason='Controller activation failed.'))]
        return [
            Node(package='abhishekbot_teleop', executable='gripper_targets',
                 parameters=[clock], output='screen'),
            Node(package='abhishekbot_teleop', executable='check_forks',
                 parameters=[clock], output='screen') if fork_test else
            Node(package='abhishekbot_teleop', executable='check_control',
                 condition=IfCondition(LaunchConfiguration('check', default='false')),
                 parameters=[clock], output='screen'),
            LogInfo(msg='CONTROL READY: drive, joint states, jaws and lift activated.'),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('check', default_value='false', choices=['true', 'false'],
                              description='Run a short motion check on a fresh start pad.'),
        DeclareLaunchArgument('spawn_objects', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(arena / 'launch/assessment_bay.launch.py')),
            launch_arguments={
                'spawn_objects': LaunchConfiguration('spawn_objects'),
                'headless': LaunchConfiguration('headless', default='false')}.items(),
        ),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[clock, {'robot_description': ParameterValue(model, value_type=str)}],
             output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='sensor_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                        '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                        '/object_scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
             output='screen'),
        Node(package='abhishekbot_teleop', executable='drive_watchdog',
             on_exit=[EmitEvent(event=Shutdown(reason='Wheel command watchdog exited.'))],
             parameters=[clock], output='screen'),
        RegisterEventHandler(OnProcessExit(target_action=controllers, on_exit=after_controllers)),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn)),
        spawn,
    ])


def generate_launch_description():
    """Keep the normal arena and both delivery modes on the original hardware."""
    return make_arena()
