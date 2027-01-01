#!/usr/bin/env python3
"""Drive ASR-SDM actuators directly from an SDL game controller."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('asr_sdm_teleop'))
    with (share / 'config' / 'asr_sdm_teleop.yaml').open(encoding='utf-8') as f:
        cfg = yaml.safe_load(f)

    return LaunchDescription([
        DeclareLaunchArgument('num_links', default_value='4'),
        Node(
            package='joy',
            executable='game_controller_node',
            parameters=[cfg['joy']],
            output='screen',
        ),
        Node(
            package='asr_sdm_teleop',
            executable='asr_sdm_actuator_teleop',
            parameters=[{'deadzone': cfg['teleop']['deadzone'],
                         'num_links': LaunchConfiguration('num_links')}],
            output='screen',
        ),
    ])
