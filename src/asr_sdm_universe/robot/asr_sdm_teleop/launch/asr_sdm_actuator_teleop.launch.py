#!/usr/bin/env python3
"""
Drive ASR-SDM actuators directly from an SDL game controller.

The teleop node takes the number of units from /robot/robot_description. Start with
description:=disable if robot_state_publisher is running already.
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = Path(get_package_share_directory('asr_sdm_teleop'))
    with (share / 'config' / 'asr_sdm_teleop.yaml').open(encoding='utf-8') as f:
        cfg = yaml.safe_load(f)

    # Resolved only when enabled, so teleop runs without the asr_sdm package.
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('asr_sdm'), 'launch', 'asr_sdm_description.launch.py'])),
        condition=IfCondition(EqualsSubstitution(LaunchConfiguration('description'), 'enable')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'description', default_value='enable', choices=['enable', 'disable'],
            description='Start robot_state_publisher with the asr_sdm model'),
        description,
        Node(
            package='joy',
            executable='game_controller_node',
            parameters=[cfg['joy']],
            output='screen',
        ),
        Node(
            package='asr_sdm_teleop',
            executable='asr_sdm_actuator_teleop',
            parameters=[{'deadzone': cfg['teleop']['deadzone']}],
            output='screen',
        ),
    ])
