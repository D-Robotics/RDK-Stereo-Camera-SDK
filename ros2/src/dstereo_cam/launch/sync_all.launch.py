# This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
# Copyright (c) 2026 D-Robotics.
# SPDX-License-Identifier: MIT
# See the LICENSE file in the project root for the full license text.

"""Launch the Livox Mid360s driver and the RDK stereo camera node together.

    ros2 launch dstereo_cam sync_all.launch.py
    ros2 launch dstereo_cam sync_all.launch.py fps:=30 rectify_enable:=false
    ros2 launch dstereo_cam sync_all.launch.py install_prefix:=/root/my_ws/install

One command starts both nodes for the radar-camera-IMU sync stack. The PTP
services (livox-ptp4l / livox-phc2sys) stay under systemd and are not managed
here; the lidar locks to the PTP grandmaster on its own and the camera latch
timestamps run in the phc2sys-disciplined system clock domain.

Environment is fixed inside the launch file: the domain (default 52) is common
to both nodes, and LD_LIBRARY_PATH puts <install_prefix>/lib ahead of
/opt/tros/humble/lib while preserving whatever was already set (the deployed
camera SDK .so must win over the older system copy; the livox SDK libraries
live in the same install/lib).
两条命令拉起雷达+相机同步栈（统一启动）。PTP 两个 systemd 服务
（livox-ptp4l / livox-phc2sys）不在本文件管理；雷达自行锁定主钟，相机门闩
时间戳运行在被 phc2sys 纪律的系统时钟域。环境在此固化：域（默认 52）两节点
共用；LD_LIBRARY_PATH 把 <install_prefix>/lib 放在 /opt/tros/humble/lib 之前
并保留既有值（部署的相机 SDK .so 必须胜过系统旧库；livox SDK 库同在
install/lib）。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

# Tuple fields: name, default string, target parameter type, and user-facing
# description. An empty default for a native output size means "pick it from the
# device model": GS130W is mounted landscape, every other model portrait.
# 元组字段：名字、默认字符串、参数目标类型、面向用户的说明。native 输出尺寸默认
# 为空表示"按设备型号取"：GS130W 横装，其余型号竖装。

PORTRAIT_SIZE = (1088, 1280)
LANDSCAPE_SIZE = (1280, 1088)

# Camera parameters mirror dstereo_cam.launch.py; defaults follow the sync
# deployment: 10 fps on the 100 ms grid, native + rectify streams, top_bottom
# stitch (stereonet input convention).
# 相机参数与 dstereo_cam.launch.py 对齐；默认值按同步部署：10 fps 挂 100 ms
# 网格、原生+矫正双流、top_bottom 拼接（stereonet 输入约定）。
CAMERA_ARGUMENTS = (
    ("device", "A1P", str, "Camera model (GS130W, GS130WI, A1 or A1P)"),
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
    ("fps", "10", int, "Camera frames per second (10 puts frames on the 100 ms grid)"),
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
        "true",
        bool,
        "Image timestamp semantics: true publishes the exposure start (trigger "
        "edge), false keeps the mid-exposure approximation",
    ),
    (
        "grid_lock",
        "true",
        bool,
        "Servo the image exposure-start phase onto the lidar 100 ms grid at "
        "startup (P0 on-chip closed loop, up to six opens)",
    ),
    (
        "grid_phase_us",
        "250",
        int,
        "Target exposure-start phase on the 100 ms grid, in microseconds; "
        "250 lands the exposure start just after the grid boundary, aligned "
        "with the lidar first-point mean (+246 us)",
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
        "top_bottom",
        str,
        "Native stitch layout (none, left_right, right_left, top_bottom, bottom_top)",
    ),
    ("rectify_enable", "true", bool, "Enable the rectify stream"),
    ("rectify_width", "640", int, "Rectify stream output width per eye"),
    ("rectify_height", "352", int, "Rectify stream output height per eye"),
    (
        "rectify_stitch",
        "top_bottom",
        str,
        "Rectify stitch layout (none, left_right, right_left, top_bottom, bottom_top)",
    ),
)

# Lidar parameters default to the current run_mid360s.sh values.
# 雷达参数默认取现行 run_mid360s.sh 的值。
LIVOX_ARGUMENTS = (
    ("xfer_format", "1", int, "Point cloud output format (1 = CustomMsg)"),
    ("publish_freq", "10.0", float, "Lidar publish frequency, in Hz"),
    ("multi_topic", "0", int, "Single topic mode 0"),
    ("data_src", "0", int, "Data source (0 = lidar)"),
    ("output_data_type", "0", int, "Output data type"),
    ("frame_id", "livox_frame", str, "Frame id for the point cloud messages"),
    (
        "user_config_path",
        "",
        str,
        "Absolute path of the livox config JSON; empty resolves to "
        "<install_prefix>/share/livox_ros_driver2/config/MID360s_config.json",
    ),
    ("cmdline_input_bd_code", "livox0000000001", str, "Livox point cloud broadcast code"),
)


def _camera_node(context):
    """Resolve the camera arguments to typed parameters and create the node."""
    device = LaunchConfiguration("device").perform(context)
    width, height = LANDSCAPE_SIZE if device == "GS130W" else PORTRAIT_SIZE

    parameters = {}
    for name, _, value_type, _ in CAMERA_ARGUMENTS:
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


def _livox_node(context):
    """Resolve the livox arguments to typed parameters and create the node."""
    user_config_path = LaunchConfiguration("user_config_path").perform(context)
    if user_config_path == "":
        # Default to the config shipped in the common install prefix.
        # 默认取公共 install 前缀下 livox 包自带的配置。
        user_config_path = PathJoinSubstitution([
            LaunchConfiguration("install_prefix"),
            "share/livox_ros_driver2/config/MID360s_config.json",
        ]).perform(context)

    parameters = {"multi_topic": int(LaunchConfiguration("multi_topic").perform(context)),
                  "output_data_type": int(LaunchConfiguration("output_data_type").perform(context)),
                  "cmdline_input_bd_code": LaunchConfiguration("cmdline_input_bd_code").perform(context),
                  "publish_freq": float(LaunchConfiguration("publish_freq").perform(context)),
                  "xfer_format": int(LaunchConfiguration("xfer_format").perform(context)),
                  "frame_id": LaunchConfiguration("frame_id").perform(context),
                  "user_config_path": user_config_path,
                  "data_src": int(LaunchConfiguration("data_src").perform(context))}

    return [Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        parameters=[parameters],
        output="screen",
    )]


def generate_launch_description():
    """Declare all arguments, fix the environment, and return both nodes."""
    install_prefix = DeclareLaunchArgument(
        "install_prefix",
        default_value="/root/zhikang.zeng/mid360/install",
        description="Common install prefix of both packages on the board",
    )
    domain = DeclareLaunchArgument(
        "domain",
        default_value="52",
        description="ROS_DOMAIN_ID shared by the lidar and camera nodes",
    )

    arguments = [install_prefix, domain]
    arguments += [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, _, description in CAMERA_ARGUMENTS + LIVOX_ARGUMENTS
    ]

    # install_prefix/lib must win over the older system copy of the SDK; join
    # with colons so whatever LD_LIBRARY_PATH was already set is kept.
    # install/lib 必须优先于系统旧版 SDK；用冒号拼接保留已有 LD_LIBRARY_PATH。
    library_path = SetEnvironmentVariable(
        "LD_LIBRARY_PATH",
        [LaunchConfiguration("install_prefix"), "/lib:",
         "/opt/tros/humble/lib:",
         EnvironmentVariable("LD_LIBRARY_PATH", default_value="")],
    )
    domain_env = SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("domain"))
    # DSC_TRACKER_FSYNC_DEBUG is deliberately NOT set here: the caller (run_sync_all.sh)
    # owns it, so 0/1 in the launching shell controls the tracker debug prints.
    # DSC_TRACKER_FSYNC_DEBUG 故意不在此设置：由调用方（run_sync_all.sh）持有，
    # 起脚本的 shell 里设 0/1 即控制 tracker 调试打印。

    return LaunchDescription(
        arguments + [library_path, domain_env,
                     OpaqueFunction(function=_camera_node),
                     OpaqueFunction(function=_livox_node)])