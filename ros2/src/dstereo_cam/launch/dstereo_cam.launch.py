# This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
# Copyright (c) 2026 D-Robotics.
# SPDX-License-Identifier: MIT
# See the LICENSE file in the project root for the full license text.

"""Launch the RDK stereo camera and optional IMU ROS 2 node.

    ros2 launch dstereo_cam dstereo_cam.launch.py
    ros2 launch dstereo_cam dstereo_cam.launch.py stitch:=top_bottom publish_gray:=true

Each launch argument is passed to the node as a parameter with the same name.
ARGUMENTS is therefore the authoritative launch-level list of defaults and types;
the node independently declares matching defaults for direct execution.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


# Tuple fields: name, default string, target parameter type, and user-facing
# description. Launch arguments begin as strings; ParameterValue performs the
# explicit conversion before the parameter reaches the node. The order mirrors
# declare_parameters() in src/dstereo_cam_node.cpp.
ARGUMENTS = (
    ("device", "GS130WI", str, "Camera model (GS130W, GS130WI, A1 or A1P)"),
    ("camera_mode", "rect", str, "Camera mode (raw, rect, or resize)"),
    (
        "stitch",
        "none",
        str,
        "Both eyes in one frame (none, left_right, right_left, top_bottom, bottom_top)",
    ),
    ("image_topic", "image_combine", str, "Stitched frame topic, used when stitch is not none"),
    ("left_image_topic", "image_left", str, "Left eye topic, used when stitch is none"),
    ("right_image_topic", "image_right", str, "Right eye topic, used when stitch is none"),
    ("imu_topic", "/imu_data", str, "IMU topic, used when the device has an IMU"),
    ("output_width", "544", int, "Output width of one eye"),
    ("output_height", "448", int, "Output height of one eye"),
    ("fps", "30", int, "Camera frames per second"),
    ("odr", "200", int, "IMU output data rate, in Hz"),
    (
        "timer_period_ms",
        "1",
        int,
        "Publish period in milliseconds; one message goes out per period, so this "
        "also caps the combined stream rate and has to stay well under it",
    ),
    ("publish_gray", "false", bool, "Also publish each image as mono8"),
    (
        "rect_enable",
        "false",
        bool,
        "Force rect mode and also publish the original (read point A) stream on "
        "<image_topic>_native with its own CameraInfo for VIO",
    ),
    (
        "native_downscale",
        "1",
        int,
        "Hardware downscale factor (1 or 2) of the _native stream; the platform "
        "scaler produces the frames and their CameraInfo intrinsics match",
    ),
    ("frame_id", "camera_link", str, "Frame of the left eye and of the stitched frame"),
    ("right_frame_id", "camera_right_link", str, "Frame of the right eye"),
    ("imu_frame_id", "imu_link", str, "Frame the IMU samples are stamped with"),
    (
        "rect_frame_id",
        "camera_link_rect",
        str,
        "Virtual frame of the rectified left stream when rect_enable publishes both streams",
    ),
    (
        "rect_right_frame_id",
        "camera_right_link_rect",
        str,
        "Virtual frame of the rectified right stream when rect_enable publishes both streams",
    ),
    (
        "raw_extrinsics_prepass",
        "true",
        bool,
        "Read the pre-RECT physical extrinsics with a throwaway RAW init so the native "
        "stream and imu_link use the sensor geometry instead of the virtual rect poses",
    ),
    (
        "tuning_file",
        "",
        str,
        "ISP effect library to load; empty keeps the platform default, "
        "'disable' loads none",
    ),
)


def generate_launch_description():
    """Declare all node parameters and return the camera launch description."""
    arguments = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, _, description in ARGUMENTS
    ]

    # Preserve integer and boolean parameter types instead of forwarding every
    # command-line launch argument as a string.
    parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=value_type)
        for name, _, value_type, _ in ARGUMENTS
    }

    node = Node(
        package="dstereo_cam",
        executable="dstereo_cam_node",
        name="dstereo_cam",
        parameters=[parameters],
        output="screen",
        emulate_tty=True,
    )

    return LaunchDescription(arguments + [node])
