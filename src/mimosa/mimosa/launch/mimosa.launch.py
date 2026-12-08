#!/usr/bin/env python3
"""Generic ROS 2 launch entry point for all MIMOSA sensor profiles."""

import json
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


PROFILES = {
    "enwide": "os_enwide.json",
    "euroc": "../os_dummy.json",
    "hornbill": "os_hornbill.json",
    "lapwing": "../os_dummy.json",
    "magpie": "../os_dummy.json",
    "newer_college": "os_newer_college.json",
    "parrot": "../os_dummy.json",
    "m113": "../os_dummy.json",
}

PROFILE_CONFIGS = {
    "m113": ("hardware_params.yaml", "mimosa_params.yaml"),
}


def _adapt_hardware(config):
    """Translate the list-based hardware params into the flat per-sensor keys MIMOSA reads.

    New format: ``lidars``/``radars``/``cameras`` are lists of sensors (each with ``name``,
    ``topic``, ``T_B_S``, ...), ``gnss``/``gt`` are single sensors, and ``platform`` may carry
    extra fields such as ``center_of_gravity``. MIMOSA currently consumes the first lidar and
    first radar; the remaining sensors are ignored here. Legacy singular ``lidar``/``radar``
    sections are passed through untouched.
    """
    config = dict(config)
    for plural, singular in (("lidars", "lidar"), ("radars", "radar")):
        sensors = config.pop(plural, None) or []
        if sensors:
            if len(sensors) > 1:
                print(
                    f"[mimosa.launch] {len(sensors)} {plural} configured; "
                    f"using '{sensors[0].get('name', 0)}' only"
                )
            primary = {key: value for key, value in sensors[0].items() if key != "name"}
            config[singular] = {**(config.get(singular) or {}), **primary}
    # Sensors MIMOSA does not consume (yet) must not become ROS parameters.
    for unused in ("cameras", "gnss", "gt"):
        config.pop(unused, None)
    return _floatify(config)


def _floatify(value):
    """Hardware numeric vectors (poses, sizes) are double arrays; YAML ints would break them."""
    if isinstance(value, dict):
        return {key: _floatify(item) for key, item in value.items()}
    if isinstance(value, list) and value and all(
        isinstance(item, (int, float)) and not isinstance(item, bool) for item in value
    ):
        return [float(item) for item in value]
    return value


def _flatten(value, prefix=""):
    result = {}
    for key, item in value.items():
        name = f"{prefix}.{key}" if prefix else key
        if isinstance(item, dict):
            result.update(_flatten(item, name))
        else:
            if isinstance(item, list):
                if any(isinstance(element, (list, dict)) for element in item):
                    # ROS 2 parameters do not support nested arrays. The config
                    # adapter recognizes this tagged YAML representation.
                    item = "__yaml__:" + yaml.safe_dump(item, default_flow_style=True).strip()
                elif any(isinstance(element, float) for element in item):
                    # ROS 2 arrays are homogeneous; normalize mixed int/float arrays.
                    item = [float(element) for element in item]
            result[name] = item
    return result


def _launch(context):
    profile = LaunchConfiguration("profile").perform(context)
    if profile not in PROFILES:
        raise RuntimeError(f"Unknown MIMOSA profile '{profile}'. Choose from: {', '.join(PROFILES)}")

    share = get_package_share_directory("mimosa")
    profile_dir = os.path.join(share, "config", profile)
    params = {}
    for config_file in PROFILE_CONFIGS.get(profile, ("params.yaml",)):
        with open(os.path.join(profile_dir, config_file), encoding="utf-8") as stream:
            params.update(_flatten(_adapt_hardware(yaml.safe_load(stream) or {})))

    with open(os.path.join(share, "model", "m113.urdf"), encoding="utf-8") as stream:
        robot_description = stream.read()

    metadata_path = os.path.normpath(os.path.join(profile_dir, PROFILES[profile]))
    with open(metadata_path, encoding="utf-8") as stream:
        params.update(_flatten(json.load(stream), "lidar.sensor"))

    overrides = [
        path
        for path in LaunchConfiguration("config_overrides").perform(context).split(os.pathsep)
        if path
    ]
    legacy_override = LaunchConfiguration("config_override").perform(context)
    if legacy_override:
        overrides.append(legacy_override)
    for override in overrides:
        with open(override, encoding="utf-8") as stream:
            params.update(_flatten(yaml.safe_load(stream)))

    params["use_sim_time"] = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    sensor_names = ["imu", "lidar", "radar", "odometry"]
    configured_topics = [params.pop(f"{sensor}.topic", "") for sensor in sensor_names]
    inputs = [
        LaunchConfiguration(f"{sensor}_topic").perform(context)
        or configured_topic
        for sensor, configured_topic in zip(sensor_names, configured_topics)
    ]

    # The IMU error node's input/output topics are set only here (launch
    # arguments), not read from the params files. MIMOSA consumes its output.
    use_imu_error = profile == "m113" and LaunchConfiguration("imu_error").perform(context).lower() == "true"
    imu_error_input_topic = LaunchConfiguration("imu_error_input_topic").perform(context)
    imu_error_output_topic = LaunchConfiguration("imu_error_output_topic").perform(context)
    if use_imu_error:
        inputs[0] = imu_error_output_topic
    internal = [
        "imu/manager/imu_in", "lidar/manager/lidar_in",
        "radar/manager/radar_in", "odometry/manager/odometry_in",
    ]
    remappings = [(source, target) for source, target in zip(internal, inputs) if target]

    rviz_env = {}
    if LaunchConfiguration("rviz_gpu").perform(context).lower() == "true":
        rviz_env = {
            "QT_OPENGL": "desktop",
            "LIBGL_ALWAYS_SOFTWARE": "0",
            "DRI_PRIME": "1",
            "__NV_PRIME_RENDER_OFFLOAD": "1",
            "__GLX_VENDOR_LIBRARY_NAME": "nvidia",
            "__VK_LAYER_NV_optimus": "NVIDIA_only",
        }

    nodes = []
    if use_imu_error:
        nodes.append(
            Node(
                package="imu_error", executable="imu_error", name="imu_error",
                output="screen",
                parameters=[{
                    "input_topic": imu_error_input_topic,
                    "output_topic": imu_error_output_topic,
                    "error_profile": LaunchConfiguration("imu_error_profile"),
                    "use_sim_time": params["use_sim_time"],
                }],
            )
        )

    nodes.extend([
        Node(
            package="mimosa", executable="mimosa_node", name="mimosa_node",
            namespace="mimosa_node", output="screen", parameters=[params],
            remappings=remappings,
        ),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            name="mimosa_robot_state_publisher", output="screen",
            parameters=[{
                "robot_description": robot_description,
                "use_sim_time": params["use_sim_time"],
            }],
            condition=IfCondition(LaunchConfiguration("viz")),
        ),
        Node(
            package="rviz2", executable="rviz2", name="rviz2",
            arguments=["-d", os.path.join(share, "rviz", "mimosa.rviz")],
            additional_env=rviz_env,
            condition=IfCondition(LaunchConfiguration("viz")), output="screen",
        ),
    ])
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="m113"),
        DeclareLaunchArgument("viz", default_value="true"),
        DeclareLaunchArgument("rviz_gpu", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "config_overrides",
            default_value="",
            description=(
                f"Ordered list of YAML override files separated by '{os.pathsep}'. "
                "Later files take precedence."
            ),
        ),
        DeclareLaunchArgument("config_override", default_value=""),
        DeclareLaunchArgument("imu_error", default_value="true"),
        DeclareLaunchArgument("imu_error_profile", default_value="MS3025"),
        DeclareLaunchArgument("imu_error_input_topic", default_value="/awsim/sensing/imu/data"),
        DeclareLaunchArgument("imu_error_output_topic", default_value="/awsim/sensing/imu/error"),
        DeclareLaunchArgument("imu_topic", default_value=""),
        DeclareLaunchArgument("lidar_topic", default_value=""),
        DeclareLaunchArgument("radar_topic", default_value=""),
        DeclareLaunchArgument("odometry_topic", default_value=""),
        OpaqueFunction(function=_launch),
    ])
