#!/usr/bin/env python3
"""Start amphix_behavior_planner with its parameter file and topic remappings."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('amphix_behavior_planner'),
        'config', 'amphix_behavior_planner.param.yaml')

    args = [
        DeclareLaunchArgument(
            'param_file', default_value=config,
            description='Parameter file of the behavior planner'),
        DeclareLaunchArgument(
            'path_topic', default_value='/planning/reference_path',
            description='nav_msgs/Path the robot follows'),
        DeclareLaunchArgument(
            'odom_topic', default_value='/visual_slam/odom',
            description='nav_msgs/Odometry of the robot'),
        DeclareLaunchArgument(
            'objects_topic', default_value='/perception/object_recognition/objects',
            description='autoware_perception_msgs/PredictedObjects around the robot'),
        DeclareLaunchArgument(
            'command_topic', default_value='/planning/velocity_command',
            description='Output amphix_behavior_planner/VelocityCommand'),
    ]

    node = Node(
        package='amphix_behavior_planner',
        executable='behavior_planner_node',
        name='behavior_planner',
        output='screen',
        parameters=[LaunchConfiguration('param_file')],
        remappings=[
            ('~/input/path', LaunchConfiguration('path_topic')),
            ('~/input/odometry', LaunchConfiguration('odom_topic')),
            ('~/input/objects', LaunchConfiguration('objects_topic')),
            ('~/output/velocity_command', LaunchConfiguration('command_topic')),
        ],
    )

    return LaunchDescription(args + [node])
