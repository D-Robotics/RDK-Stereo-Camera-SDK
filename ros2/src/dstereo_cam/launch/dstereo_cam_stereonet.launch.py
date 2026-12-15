# This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
# Copyright (c) 2026 D-Robotics.
# SPDX-License-Identifier: MIT
# See the LICENSE file for the full license text.

"""Launch the RDK stereo camera, StereoNet depth inference, and browser visualization.

    ros2 launch dstereo_cam dstereo_cam_stereonet.launch.py device:=A1P
    ros2 launch dstereo_cam dstereo_cam_stereonet.launch.py \\
        stereonet_model:=DStereoV2.4_int16_1280_704.bin

There are only two arguments.  The model file is read with hrt_model_exec to learn
the per-eye width and height it expects, and the camera rectify stream is
configured to that size with a top-bottom stitch.  The depth visualization then
reaches the browser on web channel 0 with nginx started by the websocket launch
file:

    http://<board>:8000

Rectified frames go straight into StereoNet.  Its own rectification is left as a
pass-through because the camera already produced undistorted images: the rectify
stream's camera_info reports a plain pinhole model with zero distortion.

Three TROS package layouts are recognised:
  X5:   .bin models under hobot_stereonet/config, stereonet_model_no_web.launch.py
  S100: .hbm models under hobot_stereonet/model, stereonet_model.launch.py with
        calib_method/camera-info parameters
  S600: the packaged 2.4.6 uses an older stereonet_model.launch.py without
        calib_method (need_rectify/camera_cx parameters) and models under
        model/s600 or config.  A source build of hobot_stereonet for S600 installs
        S600_*.hbm under model/ and uses the same calib_method parameter set as
        S100, which this file also handles.
"""

import os
import re
import shutil
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


STITCH = "top_bottom"
MODEL_INFO_TOOLS = ("/usr/sbin/hrt_model_exec", "/usr/hobot/bin/hrt_model_exec")

DEFAULT_MODELS = {
    "x5": "DStereoV2.4_int8_544_448.bin",
    "s100": "dstereo_s100_320_640_352_v2.4.hbm",
    "s600": "S600_DStereoV2.4_352x640.hbm",
}


def _stereonet_share():
    return get_package_share_directory("hobot_stereonet")


def _layout():
    """Return the TROS package layout: x5, s100 or s600."""
    share = _stereonet_share()
    launch_file = os.path.join(share, "launch", "stereonet_model.launch.py")
    text = ""
    try:
        with open(launch_file, encoding="utf-8", errors="ignore") as f:
            text = f.read()
    except OSError:
        pass
    if os.path.isfile(launch_file) and "calib_method" not in text:
        return "s600"
    if os.path.isdir(os.path.join(share, "config")):
        return "x5"
    return "s100"


def _model_dir():
    share = _stereonet_share()
    if _layout() == "s600":
        s600_dir = os.path.join(share, "model", "s600")
        if os.path.isdir(s600_dir):
            return s600_dir
        return os.path.join(share, "config")
    return os.path.join(share, "config" if _layout() == "x5" else "model")


def _model_path(value):
    """Resolve a bare model file name against the platform model directory."""
    if os.path.isabs(value) or "/" in value:
        return value
    path = os.path.join(_model_dir(), value)
    if os.path.isfile(path):
        return path
    fallback = os.path.join(_stereonet_share(), "config", value)
    return fallback if os.path.isfile(fallback) else path


def _default_model():
    """Pick the default model for the detected platform."""
    layout = _layout()
    share = _stereonet_share()
    if layout == "s600":
        model_dir = os.path.join(share, "model", "s600")
        if not os.path.isdir(model_dir):
            model_dir = os.path.join(share, "config")
    else:
        model_dir = os.path.join(share, "config" if layout == "x5" else "model")
    try:
        names = os.listdir(model_dir)
    except OSError:
        names = []
    # A source-built S600 package installs the S600 models under model/ and
    # uses the newer launch parameter set.
    if any(n.startswith("S600_DStereoV2.4_") and n.endswith(".hbm") for n in names):
        return "S600_DStereoV2.4_352x640.hbm"
    return DEFAULT_MODELS[layout]


def _model_info_tool():
    for path in MODEL_INFO_TOOLS:
        if os.path.isfile(path):
            return path
    return shutil.which("hrt_model_exec") or MODEL_INFO_TOOLS[0]


def _model_input_size(path):
    """Read the model's per-eye input size; returns (width, height)."""
    result = subprocess.run(
        [_model_info_tool(), "model_info", "--model_file=" + path],
        capture_output=True,
        text=True,
        timeout=60,
    )
    # X5 NCHW YUV model: valid shape: (1, 3, H, W)
    match = re.search(r"valid shape:\s*\(1,\s*3,\s*(\d+),\s*(\d+)\)", result.stdout)
    if match is not None:
        return int(match.group(2)), int(match.group(1))
    # S100/S600 NV12 model: Y plane is valid shape: (1, H, W, 1)
    match = re.search(r"valid shape:\s*\(1,\s*(\d+),\s*(\d+),\s*1\)", result.stdout)
    if match is not None:
        return int(match.group(2)), int(match.group(1))
    raise RuntimeError("cannot read the input size of model " + path)


def _stereonet(context):
    """Create the camera, StereoNet, and visualization actions."""
    device = LaunchConfiguration("device").perform(context)
    if device == "":
        raise RuntimeError(
            "device is required, for example:\n"
            "  ros2 launch dstereo_cam dstereo_cam_stereonet.launch.py device:=A1")
    layout = _layout()
    model = _model_path(LaunchConfiguration("stereonet_model").perform(context))
    width, height = _model_input_size(model)

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("dstereo_cam"),
                "launch",
                "dstereo_cam.launch.py",
            )
        ),
        launch_arguments={
            "device": device,
            "native_enable": "false",
            "rectify_width": str(width),
            "rectify_height": str(height),
            "rectify_stitch": STITCH,
        }.items(),
    )

    share = _stereonet_share()
    if layout == "s600":
        stereonet = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, "launch", "stereonet_model.launch.py")),
            launch_arguments={
                "stereonet_model_file_path": model,
                # Already rectified and stitched top/bottom by the camera.
                "stereo_image_topic": "/camera/rectify/combined",
                "camera_info_topic": "/camera/rectify/right/camera_info",
                "need_rectify": "False",
                "stereo_combine_mode": "1",
                "load_rectify_param": "False",
                "resize_before_rectify": "False",
                "use_local_image": "False",
                "use_usb_camera": "False",
                "save_image": "False",
                "save_image_all": "False",
                "postprocess": "v2",
            }.items(),
        )
        # S600 has no codec_web_visual.launch.py; start the same codec and
        # websocket nodes directly.
        view = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("hobot_codec"),
                    "launch",
                    "hobot_codec_encode.launch.py",
                )
            ),
            launch_arguments={
                "codec_in_mode": "ros",
                "codec_out_mode": "ros",
                "codec_sub_topic": "/StereoNetNode/stereonet_visual",
                "codec_in_format": "bgr8",
                "codec_pub_topic": "/image_jpeg",
                "codec_out_format": "jpeg",
                "log_level": "warn",
            }.items(),
        )
        web = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("websocket"),
                    "launch",
                    "websocket.launch.py",
                )
            ),
            launch_arguments={
                "websocket_image_topic": "/image_jpeg",
                "websocket_only_show_image": "true",
            }.items(),
        )
        return [camera, stereonet, view, web]

    launch_file = "stereonet_model_no_web.launch.py" if layout == "x5" \
        else "stereonet_model.launch.py"
    stereonet_args = {
        # The camera is this package's node, not mipi_cam.
        "stereonet_model_file_path": model,
        # Already rectified by the camera, so the calibration comes from the
        # camera_info topics and StereoNet's own rectification is identity.
        "stereo_image_topic": "/camera/rectify/combined",
        "left_camera_info_topic": "/camera/rectify/left/camera_info",
        "camera_info_topic": "/camera/rectify/right/camera_info",
        "calib_method": "none",
        "stereonet_frame_id": "camera_rectify_left",
        "stereonet_frame_id_right": "camera_rectify_right",
        # Results stay on the topics and on the web; nothing is written to disk.
        "save_result_flag": "False",
        "save_stereo_flag": "False",
        "save_disp_flag": "False",
        "save_depth_flag": "False",
        "save_visual_flag": "False",
        "save_pcd_flag": "False",
    }
    if layout == "x5":
        stereonet_args["use_mipi_cam"] = "False"
    stereonet = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", launch_file)),
        launch_arguments=stereonet_args.items(),
    )

    # Encodes /StereoNetNode/stereonet_visual and serves web channel 0.
    view = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                share,
                "launch",
                "codec_web_visual.launch.py",
            )
        )
    )

    return [camera, stereonet, view]


def generate_launch_description():
    """Declare the two launch arguments and defer the rest."""
    default_model = _default_model()
    arguments = [
        DeclareLaunchArgument(
            "device",
            default_value="",
            description="Camera model, required (GS130W, GS130WI, A1 or A1P)",
        ),
        DeclareLaunchArgument(
            "stereonet_model",
            default_value=default_model,
            description="StereoNet model under the hobot_stereonet model directory, "
                        "or an absolute path",
        ),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_stereonet)])
