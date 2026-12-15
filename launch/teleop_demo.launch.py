"""Spawn the trial robot and start all four ros2_control controllers."""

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


def generate_launch_description():
    """Give Gazebo and the state publisher exactly the same expanded URDF."""
    repo = Path(__file__).resolve().parent.parent
    arena = Path(get_package_share_directory('assessment_bay'))
    config = str(repo / 'config/controllers.yaml')
    model = xacro.process_file(
        str(repo / 'urdf/pde4430_mobile_robot.urdf.xacro'),
        mappings={'controllers': config},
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
        arguments=['joint_state_broadcaster', 'diff_drive_controller',
                   'jaw_controller', 'lift_controller', '--activate-as-group',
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
            launch_arguments={'spawn_objects': LaunchConfiguration('spawn_objects')}.items(),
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
             parameters=[clock], output='screen'),
        RegisterEventHandler(OnProcessExit(target_action=controllers, on_exit=after_controllers)),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn)),
        spawn,
    ])
