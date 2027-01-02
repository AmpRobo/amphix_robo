#!/usr/bin/env python3
"""Start amphix_behavior_planner with its parameter file and topic remappings."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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
            'joint_states_topic', default_value='/control/joint_states',
            description='sensor_msgs/JointState with the joints of the robot description'),
        DeclareLaunchArgument(
            'robot_description_topic', default_value='/robot/robot_description',
            description='URDF of the robot from robot_state_publisher'),
        DeclareLaunchArgument(
            'command_topic', default_value='/planning/velocity_command',
            description='Output asr_sdm_planning_msgs/VelocityCommand'),
        DeclareLaunchArgument(
            'steering', default_value='true',
            description='false: speed only, for a stack that does not execute the steering'),
        DeclareLaunchArgument(
            'corridor_topic', default_value='/planning/reference_corridor',
            description='asr_sdm_planning_msgs/ReferenceCorridor beside the path'),
        DeclareLaunchArgument(
            'detour_topic', default_value='/planning/detour_request',
            description='Output asr_sdm_planning_msgs/DetourRequest'),
        DeclareLaunchArgument(
            'detour', default_value='false',
            description='true: request detours around agents on the path; needs steering:=false'),
        DeclareLaunchArgument(
            'path_transient_local', default_value='false',
            description='true when the path publisher is transient-local (latched)'),
    ]

    node = Node(
        package='amphix_behavior_planner',
        executable='behavior_planner_node',
        name='behavior_planner',
        output='screen',
        parameters=[
            LaunchConfiguration('param_file'),
            {
                'steering.enabled': ParameterValue(
                    LaunchConfiguration('steering'), value_type=bool),
                'detour.enabled': ParameterValue(
                    LaunchConfiguration('detour'), value_type=bool),
                'path_transient_local': ParameterValue(
                    LaunchConfiguration('path_transient_local'), value_type=bool),
            },
        ],
        remappings=[
            ('~/input/path', LaunchConfiguration('path_topic')),
            ('~/input/odometry', LaunchConfiguration('odom_topic')),
            ('~/input/objects', LaunchConfiguration('objects_topic')),
            ('~/input/joint_states', LaunchConfiguration('joint_states_topic')),
            ('~/input/robot_description', LaunchConfiguration('robot_description_topic')),
            ('~/input/corridor', LaunchConfiguration('corridor_topic')),
            ('~/output/velocity_command', LaunchConfiguration('command_topic')),
            ('~/output/detour_request', LaunchConfiguration('detour_topic')),
        ],
    )

    return LaunchDescription(args + [node])
