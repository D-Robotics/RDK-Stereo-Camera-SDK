# This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
# Copyright (c) 2026 D-Robotics.
# SPDX-License-Identifier: MIT
# See the LICENSE file in the project root for the full license text.

"""Launch the RDK stereo camera ROS 2 node.

    ros2 launch dstereo_cam dstereo_cam.launch.py
    ros2 launch dstereo_cam dstereo_cam.launch.py device:=A1 native_width:=544 native_height:=640
    ros2 launch dstereo_cam dstereo_cam.launch.py eeprom_file:=/root/eeprom.bin

Each launch argument is passed to the node as a parameter with the same name.
ARGUMENTS is the authoritative launch-level list of defaults and types; the node
declares matching defaults for direct execution.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
    (
        "tuning_file",
        "",
        str,
        "ISP tuning JSON name resolved in the sensor effect library path, e.g. "
        "sc132gs_tuning_f2.0.json or sc132gsstd_tuning.json on RDK X5; empty "
        "passes 'disable' and the driver loads its default sc132gs_tuning.json",
    ),
    ("fps", "30", int, "Camera frames per second"),
    ("odr", "200", int, "IMU output data rate, in Hz"),
    (
        "gravity",
        "9.80665",
        float,
        "IMU accelerometer scale in m/s^2 per 1 g (standard gravity); "
        "set 1.0 to publish the acceleration in g units",
    ),
    (
        "compressed_enable",
        "false",
        bool,
        "Publish a JPEG copy of each stitched combined image (format jpeg) on "
        "<combined topic>/compressed; requires a TurboJPEG build of the node",
    ),
    (
        "compressed_scale",
        "0.5",
        float,
        "Downscale factor of the JPEG copy (0.5 or 1.0; 1.0 = full "
        "resolution). Half keeps the encode time inside one frame period on "
        "RDK X5 (full resolution measures ~85 ms there)",
    ),
    (
        "jpeg_quality",
        "85",
        int,
        "JPEG quality of the compressed copy, 1-100",
    ),
    (
        "timestamp_exposure_start",
        "false",
        bool,
        "Image timestamp semantics: true publishes the exposure start (trigger "
        "edge), false keeps the mid-exposure approximation",
    ),
    (
        "grid_lock",
        "false",
        bool,
        "Servo the image exposure-start phase onto the PTP 100 ms grid at "
        "startup (RDKX5; up to six opens)",
    ),
    (
        "grid_phase_us",
        "0",
        int,
        "Target exposure-start phase on the 100 ms grid, in microseconds",
    ),
    (
        "grid_latency_us",
        "-1",
        int,
        "Known set_attr -> exposure-start latency seed, in microseconds; "
        "-1 auto-calibrates inside init",
    ),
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
            "  ros2 launch dstereo_cam dstereo_cam.launch.py device:=A1")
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
        elif value_type is float:
            parameters[name] = float(value)
        else:
            parameters[name] = value

    return [Node(
        package="dstereo_cam",
        executable="dstereo_cam_node",
        name="dstereo_cam",
        parameters=[parameters],
        output="screen",
        emulate_tty=True,
    )]


def generate_launch_description():
    """Declare all node arguments and return the camera launch description."""
    arguments = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, _, description in ARGUMENTS
    ]

    # The size defaults depend on the device model, so the node is created from an
    # opaque function once the device argument has a value.
    return LaunchDescription(arguments + [OpaqueFunction(function=_node)])
