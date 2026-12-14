"""Inspect the saved SLAM map without running Gazebo or commanding motion."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Start a dedicated map server and the perception node for a static test."""
    saved = Path(__file__).resolve().parent.parent / 'maps' / 'assessment_bay.yaml'
    view = saved.parent.parent / 'rviz' / 'bay.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(saved)),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        Node(package='nav2_map_server', executable='map_server', name='bay_map_server',
             parameters=[{'yaml_filename': LaunchConfiguration('map')}], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='bay_map_manager', output='screen',
             parameters=[{'autostart': True, 'node_names': ['bay_map_server']}]),
        Node(package='abhishekbot_perception', executable='detect_bay', output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(view)],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
