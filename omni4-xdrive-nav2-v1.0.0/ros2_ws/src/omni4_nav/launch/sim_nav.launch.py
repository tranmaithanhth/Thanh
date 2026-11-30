#!/usr/bin/env python3
"""Gazebo Classic + Omni4 X-drive + Nav2 map/planner/controller servers.

Requires a colcon-built omni4_nav and run tools/generate_map.py before build.
SetEnvironmentVariable adds compiled Gazebo plugin path from ament prefix.
"""
import os
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import (get_package_prefix,
                                         get_package_share_directory)


def generate_launch_description():
    share = get_package_share_directory('omni4_nav')
    prefix = get_package_prefix('omni4_nav')
    gazebo_share = get_package_share_directory('gazebo_ros')
    world_file = os.path.join(share, 'worlds', 'flat.world')
    model_file = os.path.join(share, 'models', 'omni4', 'model.sdf')
    map_file = os.path.join(share, 'maps', 'arena.yaml')
    param_file = os.path.join(share, 'config', 'nav2_params.yaml')

    plugin_path = os.path.join(prefix, 'lib') + os.pathsep + os.environ.get('GAZEBO_PLUGIN_PATH', '')
    model_path = os.path.join(share, 'models') + os.pathsep + os.environ.get('GAZEBO_MODEL_PATH', '')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('world', default_value=world_file),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', plugin_path),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world'), 'verbose': 'true'}.items()),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-file', model_file, '-entity', 'omni4',
                        '-x', '-4.0', '-y', '-3.3', '-z', '0.20']),
        # Simulation-only map localization: identity transform, no AMCL claim.
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['0','0','0','0','0','0','map','odom'], output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['0.20','0','0.13','0','0','0','base_link','laser_link'],
             output='screen'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[param_file, {'yaml_filename': map_file}]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[param_file]),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[param_file]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'bond_timeout': 10.0,
                          'node_names': ['map_server', 'planner_server', 'controller_server']}]),
    ])
