#!/bin/bash
#
# RDK X5 双目相机 (A1P) ROS2 节点启动脚本 (TROS humble)
# 参照 drtabmap/scripts/run_dstereo_cam.sh，参数对齐 SDK 0.2.0 双流 API：
#   native  流 = 传感器原生分辨率鱼眼图 (VIO 用)
#   rectify 流 = 矫正图 (深度/检测用, 需相机 EEPROM 标定)
# top_bottom = 左目在上、右目在下 (stereonet 输入约定)
#
# 用法:
#   ./run_dstereo_cam.sh
#   ./run_dstereo_cam.sh --rectify_enable True --rectify_width 576 --rectify_height 320
#   ./run_dstereo_cam.sh --device GS130W --fps 30
#   ./run_dstereo_cam.sh --native_stitch none
#   ./run_dstereo_cam.sh --timestamp_exposure_start False
#   ./run_dstereo_cam.sh --gravity 1.0   # IMU 加速度发布单位变为 g
#   ./run_dstereo_cam.sh --compressed_enable True
#
# 参数 (均可省略, 用下方默认值):
#   --device --eeprom_file --fps --odr
#   --gravity (IMU 加速度每 1g 对应的 m/s² 换算系数; 默认 9.80665,
#                    设为 1.0 时 /imu 加速度单位就是 g, 不再是 m/s²)
#   --native_enable --native_width --native_height --native_stitch
#   --rectify_enable --rectify_width --rectify_height --rectify_stitch
#   --compressed_enable (True=发布 combined 帧的 JPEG 压缩图; 需节点编译时带 TurboJPEG)
#   --compressed_scale  (压缩图降采样系数: 0.5 或 1.0; X5 全分辨率编码约 85ms,
#                        默认 0.5 半分辨率可落入单帧预算)
#   --jpeg_quality (JPEG 质量 1-100)
#   --log_level
#   --timestamp_exposure_start (True=曝光起点/触发沿, False=曝光中点近似)
#
# 话题 (固定): /camera/native/{left,right,combined}(/camera_info) 原生流
#              /camera/rectify/{left,right,combined}(/camera_info) 矫正流
#              /camera/native/combined/compressed  原生 combined 压缩图 (需压缩开关打开)
#              /camera/rectify/combined/compressed 矫正 combined 压缩图 (需压缩开关打开)
#              /imu                    IMU (若相机带 IMU)
#
# native_stitch/rectify_stitch 取值: none | left_right | right_left | top_bottom | bottom_top
# rectify_enable True: 双流。主线程同时发布原生流与矫正流。
# rectify_enable False (默认): 仅发布原生流, 适合先验证相机/链路本身。

source /opt/tros/humble/setup.bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/install/setup.bash"
export ROS_DOMAIN_ID=52
# .so 路径无需手写 export：source install/setup.bash 时包的 ament 钩子已把
# install/lib 前置进 LD_LIBRARY_PATH（部署的 libdstereocam/livox SDK 优先于系统旧库）。

device=A1P              # camera model: GS130W | GS130WI | A1 | A1P | YG_U211A
eeprom_file=            # EEPROM calibration bin: empty = from hardware
fps=30                  # camera frame rate
odr=200                 # IMU output data rate, Hz
gravity=9.80665   # IMU 加速度每 1g 对应的 m/s²（标准重力）；设为 1.0 时发布单位为 g
timestamp_exposure_start=True # 帧时间戳语义: True=曝光起点(触发沿), False=曝光中点近似
compressed_enable=False # JPEG 压缩图发布（/camera/*/combined/compressed，供 FAST-LIVO2 等外部消费）
compressed_scale=0.5  # 压缩图降采样系数 0.5/1.0；X5 全分辨率编码约 85ms，0.5 半分辨率落入单帧预算
jpeg_quality=85       # JPEG 质量 1-100
native_enable=True      # native stream: sensor-resolution fisheye
native_width=1088       # native eye width
native_height=1280      # native eye height (竖屏)
native_stitch=top_bottom # native combined layout
rectify_enable=True    # rectify stream (needs calibrated EEPROM)
rectify_width=640       # rectify eye width
rectify_height=352      # rectify eye height
rectify_stitch=top_bottom # rectify combined layout
log_level=INFO          # node log level

while [[ $# -gt 0 ]]; do
  case $1 in
    --device) device=$2; shift 2 ;;
    --eeprom_file) eeprom_file=$2; shift 2 ;;
    --fps) fps=$2; shift 2 ;;
    --odr) odr=$2; shift 2 ;;
    --gravity) gravity=$2; shift 2 ;;
    --timestamp_exposure_start) timestamp_exposure_start=$2; shift 2 ;;
    --compressed_enable) compressed_enable=$2; shift 2 ;;
    --compressed_scale) compressed_scale=$2; shift 2 ;;
    --jpeg_quality) jpeg_quality=$2; shift 2 ;;
    --native_enable) native_enable=$2; shift 2 ;;
    --native_width) native_width=$2; shift 2 ;;
    --native_height) native_height=$2; shift 2 ;;
    --native_stitch) native_stitch=$2; shift 2 ;;
    --rectify_enable) rectify_enable=$2; shift 2 ;;
    --rectify_width) rectify_width=$2; shift 2 ;;
    --rectify_height) rectify_height=$2; shift 2 ;;
    --rectify_stitch) rectify_stitch=$2; shift 2 ;;
    --log_level) log_level=$2; shift 2 ;;
    *) echo "unknown param: $1"; exit 1 ;;
  esac
done

EEPROM_ARGS=""
[ -n "$eeprom_file" ] && EEPROM_ARGS="-p eeprom_file:=$eeprom_file"

exec ros2 run dstereo_cam dstereo_cam_node --ros-args \
-p device:=$device \
-p fps:=$fps -p odr:=$odr \
-p gravity:=$gravity \
-p timestamp_exposure_start:=$timestamp_exposure_start \
-p compressed_enable:=$compressed_enable \
-p compressed_scale:=$compressed_scale \
-p jpeg_quality:=$jpeg_quality \
-p native_enable:=$native_enable \
-p native_width:=$native_width -p native_height:=$native_height \
-p native_stitch:=$native_stitch \
-p rectify_enable:=$rectify_enable \
-p rectify_width:=$rectify_width -p rectify_height:=$rectify_height \
-p rectify_stitch:=$rectify_stitch \
$EEPROM_ARGS \
--log-level $log_level