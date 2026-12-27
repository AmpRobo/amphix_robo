#!/usr/bin/env python3
"""Launch the planning simulator stack.

Node parameters live in config/planning_simulator.yaml.

    ros2 launch planning_simulator planning_simulator.launch.py
    ros2 launch planning_simulator planning_simulator.launch.py teleop:=enable
    ros2 launch planning_simulator planning_simulator.launch.py map_type:=maze2d
    ros2 launch planning_simulator planning_simulator.launch.py forge_bridge:=disable
"""

import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _enabled(flag: LaunchConfiguration) -> IfCondition:
    return IfCondition(PythonExpression(["'", flag, "' == 'enable'"]))


def _load_params(path: str) -> dict:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)["/**"]["ros__parameters"]


def generate_launch_description():
    pkg_share = get_package_share_directory("planning_simulator")
    forge_bridge_params = _load_params(
        os.path.join(pkg_share, "config", "planning_simulator.yaml"))["forge_bridge"]
    rviz_config = os.path.join(pkg_share, "config", "rviz.rviz")
    map_generator_config = os.path.join(
        get_package_share_directory("asr_sdm_map_generator"),
        "config", "asr_sdm_map_generator.yaml")

    robot_model = LaunchConfiguration("robot_model")
    odom_source = LaunchConfiguration("odom_source")
    control = LaunchConfiguration("control")
    teleop = LaunchConfiguration("teleop")
    planning = LaunchConfiguration("planning")
    behavior = LaunchConfiguration("behavior")
    log_collector = LaunchConfiguration("log_collector")
    forge_bridge = LaunchConfiguration("forge_bridge")
    broker_username = LaunchConfiguration("broker_username")
    broker_password = LaunchConfiguration("broker_password")
    map_type = LaunchConfiguration("map_type")

    sim_odom = "/control/asr_sdm/odom"
    vins_odom = "/localization/video_inertial_navigation_systems/odometry"

    robot_model_arg = DeclareLaunchArgument(
        "robot_model",
        default_value="asr_sdm",
        description="Robot model package; must provide launch/<name>_description.launch.py")
    odom_source_arg = DeclareLaunchArgument(
        "odom_source",
        default_value="auto",
        choices=["auto", "control", "vins"],
        description="Odometry that drives the robot model pose")
    control_arg = DeclareLaunchArgument(
        "control",
        default_value="enable",
        choices=["enable", "disable"],
        description="Start asr_sdm_control_manager kinematic controller")
    teleop_arg = DeclareLaunchArgument(
        "teleop",
        default_value="disable",
        choices=["enable", "disable"],
        description="Start asr_sdm_teleop gamepad teleop chain")
    planning_arg = DeclareLaunchArgument(
        "planning",
        default_value="disable",
        choices=["enable", "disable"],
        description="Start asr_sdm_planning_manager planning chain")
    behavior_arg = DeclareLaunchArgument(
        "behavior",
        default_value="disable",
        choices=["enable", "disable"],
        description="With planning: let amphix_behavior_planner set the speed and go around "
                    "standing agents")
    log_collector_arg = DeclareLaunchArgument(
        "log_collector",
        default_value="enable",
        choices=["enable", "disable"],
        description="Start asr_sdm_log_collector (merged rotating logs)")
    forge_bridge_arg = DeclareLaunchArgument(
        "forge_bridge",
        default_value="enable",
        choices=["enable", "disable"],
        description="Start amphix_forge_bridge: shows the simulated robot in AmphiX Forge through "
                    "an MQTT broker (see its broker_url / broker_username / broker_password)")
    broker_username_arg = DeclareLaunchArgument(
        "broker_username",
        default_value=str(forge_bridge_params["broker_username"]),
        description="MQTT user of amphix_forge_bridge; must equal its robot_id (default: the host "
                    "name), which the broker's access rules are based on. Default set in "
                    "config/planning_simulator.yaml")
    broker_password_arg = DeclareLaunchArgument(
        "broker_password",
        default_value=EnvironmentVariable(
            "AMPHIX_FORGE_MQTT_PASSWORD",
            default_value=str(forge_bridge_params["broker_password"])),
        description="MQTT password of amphix_forge_bridge (else AMPHIX_FORGE_MQTT_PASSWORD, else "
                    "config/planning_simulator.yaml)")
    map_type_arg = DeclareLaunchArgument(
        "map_type",
        default_value="random_forest",
        choices=["random_forest", "perlin3d", "post2d", "maze2d", "maze3d"],
        description="asr_sdm_map_generator map type; per-type settings live in "
                    "asr_sdm_map_generator/config/asr_sdm_map_generator.yaml")

    random_map_sensing = Node(
        package="asr_sdm_map_generator",
        executable="random_forest_test",
        name="random_map_sensing",
        output="screen",
        emulate_tty=True,
        parameters=[
            map_generator_config,
            {
                "init_state_x": -5.0,
                "init_state_y": 0.0,
                "map.type": map_type,
                "sensing.enable_click_map": True,
                "topics.add_static_obstacle":
                    "/simulator/planning_simulator/add_static_obstacle",
            },
        ],
        remappings=[("odometry", sim_odom)],
    )

    odom_visualization = Node(
        package="odom_visualization",
        executable="odom_visualization",
        name="odom_visualization_ukf",
        output="screen",
        parameters=[{
            "color.a": 0.8,
            "color.r": 1.0,
            "color.g": 0.0,
            "color.b": 0.0,
            "covariance_scale": 100.0,
            "tf45": True,
            "odom_topics": [sim_odom, vins_odom],
        }],
        condition=IfCondition(PythonExpression(["'", odom_source, "' == 'auto'"])),
    )
    odom_visualization_control = Node(
        package="odom_visualization",
        executable="odom_visualization",
        name="odom_visualization_ukf",
        output="screen",
        parameters=[{
            "color.a": 0.8,
            "color.r": 1.0,
            "color.g": 0.0,
            "color.b": 0.0,
            "covariance_scale": 100.0,
            "tf45": True,
            "odom_topics": [sim_odom],
        }],
        condition=IfCondition(PythonExpression(["'", odom_source, "' == 'control'"])),
    )
    odom_visualization_vins = Node(
        package="odom_visualization",
        executable="odom_visualization",
        name="odom_visualization_ukf",
        output="screen",
        parameters=[{
            "color.a": 0.8,
            "color.r": 1.0,
            "color.g": 0.0,
            "color.b": 0.0,
            "covariance_scale": 100.0,
            "tf45": True,
            "odom_topics": [vins_odom],
        }],
        condition=IfCondition(PythonExpression(["'", odom_source, "' == 'vins'"])),
    )

    robot_description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare(robot_model),
                "launch",
            ]),
            "/",
            robot_model,
            "_description.launch.py",
        ]),
    )

    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("asr_sdm_control_manager"),
                "launch", "asr_sdm_control_manager.launch.py")),
        condition=_enabled(control),
    )
    teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("asr_sdm_teleop"),
                "launch", "asr_sdm_teleop.launch.py")),
        condition=_enabled(teleop),
    )
    planning_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("asr_sdm_planning_manager"),
                "launch", "asr_sdm_planning_manager.launch.py")),
        launch_arguments={
            "odom_topic": sim_odom,
            "use_behavior_planner": PythonExpression(
                ["'true' if '", behavior, "' == 'enable' else 'false'"]),
        }.items(),
        condition=_enabled(planning),
    )
    log_collector_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("asr_sdm_log_collector"),
                "launch", "asr_sdm_log_collector.launch.py")),
        condition=_enabled(log_collector),
    )

    # Its other launch arguments (broker_url, robot_id, robot_name, ...) are visible here too:
    # `planning_simulator.launch.py robot_name:=...` reaches it without being passed on.
    forge_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("amphix_forge_bridge"),
                "launch", "amphix_forge_bridge.launch.py")),
        launch_arguments={
            "broker_username": broker_username,
            "broker_password": broker_password,
        }.items(),
        condition=_enabled(forge_bridge),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz",
        arguments=["-d", rviz_config],
    )

    return LaunchDescription([
        robot_model_arg,
        odom_source_arg,
        control_arg,
        teleop_arg,
        planning_arg,
        behavior_arg,
        log_collector_arg,
        forge_bridge_arg,
        broker_username_arg,
        broker_password_arg,
        map_type_arg,
        random_map_sensing,
        odom_visualization,
        odom_visualization_control,
        odom_visualization_vins,
        robot_description,
        control_launch,
        teleop_launch,
        planning_launch,
        log_collector_launch,
        forge_bridge_launch,
        rviz,
    ])
