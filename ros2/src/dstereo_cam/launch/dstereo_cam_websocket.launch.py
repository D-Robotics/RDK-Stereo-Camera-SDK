# This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
# Copyright (c) 2026 D-Robotics.
# SPDX-License-Identifier: MIT
# See the LICENSE file in the project root for the full license text.

"""Launch the RDK stereo camera and expose one image mode in the browser viewer.

    ros2 launch dstereo_cam dstereo_cam_websocket.launch.py
    ros2 launch dstereo_cam dstereo_cam_websocket.launch.py view:=native_independent
    ros2 launch dstereo_cam dstereo_cam_websocket.launch.py native_stitch:=left_right

The camera comes from dstereo_cam.launch.py, so every camera argument is
available here with the same defaults and descriptions.

Only one image mode is served.  With view left at auto, the first available mode
in this order is used:

    rectify_combined, rectify_independent, native_combined, native_independent

A stitched mode needs that stream's stitch layout to be set; a split mode needs
the stream to be enabled.  Split modes put the left eye on channel 0 and the
right eye on channel 1, so the single-channel combined modes also use channel 0.

    http://<board>:8000
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


JPEG_QUALITY = 80.0
VIEW_CHOICES = (
    "auto",
    "rectify_combined",
    "rectify_independent",
    "native_combined",
    "native_independent",
)


def _require_device(context):
    """Fail early with the viewer's own usage when device was not given."""
    if LaunchConfiguration("device").perform(context) == "":
        raise RuntimeError(
            "device is required, for example:\n"
            "  ros2 launch dstereo_cam dstereo_cam_websocket.launch.py device:=A1")


def _enabled(context, flag):
    return LaunchConfiguration(flag).perform(context).lower() == "true"


def _stitched(context, flag):
    return LaunchConfiguration(flag).perform(context) != "none"


def _resolve_view(context):
    """Return the mode to serve, following the fixed priority when view is auto."""
    requested = LaunchConfiguration("view").perform(context)
    if requested not in VIEW_CHOICES:
        raise RuntimeError(
            "view must be one of: " + ", ".join(VIEW_CHOICES))

    rectify_ready = _enabled(context, "rectify_enable")
    native_ready = _enabled(context, "native_enable")

    if requested != "auto":
        stream, kind = requested.split("_")
        if stream == "rectify" and not rectify_ready:
            raise RuntimeError("view " + requested + " needs rectify_enable")
        if stream == "native" and not native_ready:
            raise RuntimeError("view " + requested + " needs native_enable")
        if kind == "combined" and not _stitched(context, stream + "_stitch"):
            raise RuntimeError("view " + requested + " needs " + stream + "_stitch")
        return requested

    if rectify_ready and _stitched(context, "rectify_stitch"):
        return "rectify_combined"
    if rectify_ready:
        return "rectify_independent"
    if native_ready and _stitched(context, "native_stitch"):
        return "native_combined"
    if native_ready:
        return "native_independent"
    raise RuntimeError("no stream is enabled")


def _encode(sub_topic, pub_topic, name, channel, fps):
    """Create one hobot_codec node that converts an NV12 topic to JPEG."""
    return Node(
        package="hobot_codec",
        executable="hobot_codec_republish",
        name=name,
        parameters=[
            {
                "channel": channel,
                "in_mode": "ros",
                "in_format": "nv12",
                "out_mode": "ros",
                "out_format": "jpeg",
                "sub_topic": sub_topic,
                "pub_topic": pub_topic,
                "jpg_quality": JPEG_QUALITY,
                "input_framerate": fps,
            }
        ],
        output="screen",
        ros_arguments=["--log-level", "error"],
    )


def _websocket_include(image_topic, channel):
    """Include the first websocket channel; it also starts nginx."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("websocket"),
                "launch",
                "websocket.launch.py",
            )
        ),
        launch_arguments={
            "websocket_image_topic": image_topic,
            "websocket_image_type": "mjpeg",
            "websocket_channel": str(channel),
            "websocket_only_show_image": "True",
            "log_level": "error",
        }.items(),
    )


def _websocket_node(image_topic, channel, name):
    """Create a named websocket channel; nginx comes from the include above."""
    return Node(
        package="websocket",
        executable="websocket",
        name=name,
        parameters=[
            {
                "image_topic": image_topic,
                "image_type": "mjpeg",
                "only_show_image": True,
                "output_fps": 0,
                "smart_topic": "/hobot_mono2d_body_detection",
                "channel": channel,
            }
        ],
        output="screen",
        ros_arguments=["--log-level", "error"],
    )


def _web(context):
    """Create the encoder and websocket channels for the resolved mode."""
    mode = _resolve_view(context)
    fps = int(LaunchConfiguration("fps").perform(context))
    stream, kind = mode.split("_")
    base = "/camera/" + stream

    if kind == "combined":
        images = (("combined", base + "/combined"),)
    else:
        images = (("left", base + "/left"), ("right", base + "/right"))

    nodes = []
    for channel, (eye, topic) in enumerate(images):
        jpeg_topic = "/image_jpeg_%s_%s" % (stream, eye)
        nodes.append(
            _encode(topic, jpeg_topic, "hobot_codec_%s_%s" % (stream, eye), channel, fps))
        if channel == 0:
            nodes.append(_websocket_include(jpeg_topic, channel))
        else:
            nodes.append(_websocket_node(jpeg_topic, channel, "websocket_%s_%s" % (stream, eye)))
    return nodes


def generate_launch_description():
    """Return the camera plus deferred browser-streaming launch description."""
    device_argument = DeclareLaunchArgument(
        "device",
        default_value="",
        description="Camera model, required (GS130W, GS130WI, A1, A1P or YG_U211A)",
    )

    view_argument = DeclareLaunchArgument(
        "view",
        default_value="auto",
        description="Image mode to serve: auto, rectify_combined, rectify_independent, "
                    "native_combined or native_independent",
    )

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("dstereo_cam"),
                "launch",
                "dstereo_cam.launch.py",
            )
        )
    )

    # The include declares the stream flags and stitch layouts, and _web reads
    # them back out of the context it fills in.
    return LaunchDescription(
        [
            device_argument,
            view_argument,
            OpaqueFunction(function=_require_device),
            camera,
            OpaqueFunction(function=_web),
        ]
    )
