# This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
# Copyright (c) 2026 D-Robotics.
# SPDX-License-Identifier: MIT
# See the LICENSE file in the project root for the full license text.

"""Launch the RDK stereo camera node inside a multithreaded component container.

    ros2 launch dstereo_cam dstereo_cam_component.launch.py device:=A1
    ros2 launch dstereo_cam dstereo_cam_component.launch.py device:=A1 container:=/tros_container

Each launch argument is passed to the node as a parameter with the same name.
ARGUMENTS is the authoritative launch-level list of defaults and types; the node
declares matching defaults for direct execution.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode


# Tuple fields: name, default string, target parameter type, and user-facing
# description. An empty default for an output size means "pick it from the device
# model": GS130W is mounted landscape, every other model portrait.

PORTRAIT_SIZE = (1088, 1280)
LANDSCAPE_SIZE = (1280, 1088)
SIZE_ARGUMENTS = ("native_width", "native_height", "rectify_width", "rectify_height")
ARGUMENTS = (
    ("device", "", str, "Camera model, required (GS130W, GS130WI, A1 or A1P)"),
    (
        "eeprom_file",
        "",
        str,
        "Raw .bin EEPROM image to use instead of the hardware EEPROM; "
        "empty reads the hardware",
    ),
    ("fps", "30", int, "Camera frames per second"),
    ("odr", "200", int, "IMU output data rate, in Hz"),
    ("imu_fsync_falling_edge", "false", bool, "Latch the IMU FSYNC on the falling edge of the trigger pulse"),
    ("native_enable", "true", bool, "Enable the native stream"),
    ("native_width", "", int, "Native stream output width per eye; empty follows the device"),
    ("native_height", "", int, "Native stream output height per eye; empty follows the device"),
    (
        "native_stitch",
        "left_right",
        str,
        "Native stitch layout (none, left_right, right_left, top_bottom, bottom_top)",
    ),
    ("rectify_enable", "true", bool, "Enable the rectify stream"),
    ("rectify_width", "", int, "Rectify stream output width per eye; empty follows the device"),
    ("rectify_height", "", int, "Rectify stream output height per eye; empty follows the device"),
    (
        "rectify_stitch",
        "left_right",
        str,
        "Rectify stitch layout (none, left_right, right_left, top_bottom, bottom_top)",
    ),
)


def _node(context):
    """Resolve the launch arguments to typed parameters and create the node."""
    device = LaunchConfiguration("device").perform(context)
    if device == "":
        raise RuntimeError(
            "device is required, for example:\n"
            "  ros2 launch dstereo_cam dstereo_cam_component.launch.py device:=A1")
    width, height = LANDSCAPE_SIZE if device == "GS130W" else PORTRAIT_SIZE

    parameters = {}
    for name, _, value_type, _ in ARGUMENTS:
        value = LaunchConfiguration(name).perform(context)
        if value_type is bool:
            parameters[name] = value.lower() == "true"
        elif value_type is int:
            if value == "":
                parameters[name] = width if name.endswith("_width") else height
            else:
                parameters[name] = int(value)
        else:
            parameters[name] = value

    component = ComposableNode(
        package="dstereo_cam",
        plugin="dstereo_cam::DstereoCamNode",
        name="dstereo_cam",
        parameters=[parameters],
    )
    container = LaunchConfiguration("container").perform(context)
    if container:
        return [LoadComposableNodes(
            target_container=container,
            composable_node_descriptions=[component],
        )]
    return [ComposableNodeContainer(
        package="rclcpp_components",
        executable="component_container_mt",
        name="dstereo_cam_container",
        namespace="",
        composable_node_descriptions=[component],
        output="screen",
        emulate_tty=True,
    )]


def generate_launch_description():
    """Declare all node arguments and return the camera launch description."""
    arguments = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, _, description in ARGUMENTS
    ]
    arguments.append(DeclareLaunchArgument(
        "container",
        default_value="",
        description="Existing multithreaded component container; empty starts one",
    ))

    # The size defaults depend on the device model, so the node is created from an
    # opaque function once the device argument has a value.
    return LaunchDescription(arguments + [OpaqueFunction(function=_node)])
