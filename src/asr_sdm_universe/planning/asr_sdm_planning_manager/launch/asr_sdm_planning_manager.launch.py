#!/usr/bin/env python3
"""ROS 2 launch file for the topological replanning demo.

Port of topo_replan.launch / topo_algorithm.xml. Starts planning_manager_node (in
topological replanning mode) and traj_server. The external ROS 1 simulator stack
is not launched here; provide your own odometry / sensor sources.

Node parameters live in config/topo_replan.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("asr_sdm_planning_manager"),
        "config", "topo_replan.yaml")

    odom_topic_arg = DeclareLaunchArgument(
        "odom_topic", default_value="/visual_slam/odom",
        description="Topic of your odometry such as VIO or LIO")
    cmd_topic_arg = DeclareLaunchArgument(
        "cmd_topic", default_value="/control/asr_sdm/robot_cmd",
        description="Trajectory command topic consumed by asr_sdm_control_manager")
    odom_topic = LaunchConfiguration("odom_topic")
    cmd_topic = LaunchConfiguration("cmd_topic")
    use_behavior_planner_arg = DeclareLaunchArgument(
        "use_behavior_planner", default_value="false",
        description="Start amphix_behavior_planner and let it set the speed along the trajectory")
    objects_topic_arg = DeclareLaunchArgument(
        "objects_topic", default_value="/perception/object_recognition/objects",
        description="autoware_perception_msgs/PredictedObjects for the behavior planner")
    use_detours_arg = DeclareLaunchArgument(
        "use_detours", default_value="true",
        description="With use_behavior_planner: go around agents standing on the path")
    use_behavior_planner = LaunchConfiguration("use_behavior_planner")
    behavior_enable = {
        "behavior.enable": ParameterValue(use_behavior_planner, value_type=bool)}

    planning_manager_node = Node(
        package="asr_sdm_planning_manager",
        executable="planning_manager_node",
        name="planning_manager_node",
        output="screen",
        parameters=[
            config,
            {"esdf_map.simulation_odom_topic": odom_topic},
            behavior_enable,
        ],
        remappings=[
            ("odom", odom_topic),
            ("/esdf_map/odom", odom_topic),
            ("/esdf_map/cloud", "/pcl_render_node/cloud"),
            ("/esdf_map/pose", "/pcl_render_node/camera_pose"),
            ("/esdf_map/depth", "/pcl_render_node/depth"),
        ],
    )

    traj_server = Node(
        package="asr_sdm_planning_manager",
        executable="traj_server",
        name="traj_server",
        output="screen",
        parameters=[config, behavior_enable],
        remappings=[
            ("/position_cmd", cmd_topic),
            ("odom", odom_topic),
        ],
    )

    # Resolved only when enabled, so the planner runs without the package.
    behavior_planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("amphix_behavior_planner"),
            "launch", "amphix_behavior_planner.launch.py"])),
        launch_arguments={
            "path_topic": "/planning/reference_path",
            "path_transient_local": "true",
            "command_topic": "/planning/velocity_command",
            "odom_topic": odom_topic,
            "objects_topic": LaunchConfiguration("objects_topic"),
            # The speed is planned along the path that is really driven, detours included.
            "steering": "false",
            "detour": LaunchConfiguration("use_detours"),
        }.items(),
        condition=IfCondition(use_behavior_planner),
    )

    return LaunchDescription([
        odom_topic_arg,
        cmd_topic_arg,
        use_behavior_planner_arg,
        objects_topic_arg,
        use_detours_arg,
        planning_manager_node,
        traj_server,
        behavior_planner,
    ])
