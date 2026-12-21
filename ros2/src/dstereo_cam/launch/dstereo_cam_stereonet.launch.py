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

Two TROS package layouts are supported:
  X5:  .bin models under hobot_stereonet/config and stereonet_model_no_web.launch.py
  new: .hbm models under hobot_stereonet/model and stereonet_model.launch.py with
       calib_method/camera-info parameters (RDK S100, and a source build of
       hobot_stereonet for RDK S600)

The packaged S600 hobot_stereonet 2.4.6 uses an older parameter set and cannot run
the S600 StereoNet model; it is rejected with a build hint.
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
    "new": "dstereo_s100_320_640_352_v2.4.hbm",
}


def _stereonet_share():
    return get_package_share_directory("hobot_stereonet")


def _layout():
    """Return the hobot_stereonet layout: legacy X5, or the new parameter set."""
    share = _stereonet_share()
    if os.path.isdir(os.path.join(share, "config")):
        if os.path.isfile(os.path.join(share, "launch", "stereonet_model_no_web.launch.py")):
            return "x5"
        raise RuntimeError(
            "hobot_stereonet is the old 2.4.6 package without S600 support; build "
            "hobot_stereonet from source with -DPLATFORM_S600=ON and source that "
            "workspace (see README)"
        )
    launch_file = os.path.join(share, "launch", "stereonet_model.launch.py")
    try:
        with open(launch_file, encoding="utf-8", errors="ignore") as f:
            text = f.read()
    except OSError:
        text = ""
    if "calib_method" not in text:
        raise RuntimeError(
            "hobot_stereonet is too old for this camera; build it from source and "
            "source that workspace (see README)"
        )
    return "new"


def _model_dir():
    return os.path.join(
        _stereonet_share(), "config" if _layout() == "x5" else "model"
    )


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
    try:
        names = os.listdir(_model_dir())
    except OSError:
        names = []
    # A source-built S600 package installs S600 models under model/.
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
    match = re.search(r"valid shape:\s*\(1,\s*3,\s*(\d+),\s*(\d+),?\s*\)", result.stdout)
    if match is not None:
        return int(match.group(2)), int(match.group(1))
    # S100/S600 NV12 model: Y plane is valid shape: (1, H, W, 1)
    match = re.search(r"valid shape:\s*\(1,\s*(\d+),\s*(\d+),\s*1,?\s*\)", result.stdout)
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
            description="Camera model, required (GS130W, GS130WI, A1, A1P or YG_U211A)",
        ),
        DeclareLaunchArgument(
            "stereonet_model",
            default_value=default_model,
            description="StereoNet model under the hobot_stereonet model directory, "
                        "or an absolute path",
        ),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_stereonet)])
