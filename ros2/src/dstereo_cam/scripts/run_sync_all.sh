#!/bin/bash
#
# RDK X5 雷达-相机-IMU 同步栈统一启动（Mid360s + A1P 双目 + ICM-42688-P）
# 一个 launch 拉起 livox_ros_driver2 + dstereo_cam 两个节点，替代
# run_mid360s.sh + run_dstereo_cam.sh 分启。
#
# PTP 主钟 / 系统时钟纪律由 systemd 服务 livox-ptp4l / livox-phc2sys 常驻
# 管理（开机自启），不在本脚本内启动。雷达自行锁定 PTP 主钟，相机门闩时间戳
# 取自被 phc2sys 纪律后的系统时钟域。
#
# 用法:
#   ./run_sync_all.sh
#   ./run_sync_all.sh --native_width 640 --native_height 400
#   ./run_sync_all.sh --rectify_width 960 --rectify_height 540
#   ./run_sync_all.sh --odr 400
#   ./run_sync_all.sh --gravity 9.80665   # IMU 加速度发布单位变回 m/s²
#   ./run_sync_all.sh --compressed_enable True   # 发布 JPEG 压缩图给 FAST-LIVO2
#
# 参数 (均可省略, 用下方默认值):
#   --native_width --native_height   native 流单目分辨率 (默认 1088x1280 竖屏)
#   --rectify_width --rectify_height rectify 流单目分辨率 (默认 1088x1280 竖屏)
#   --odr                            IMU 输出频率, Hz (默认 200)
#   --gravity                  IMU 加速度每 1g 对应的 m/s² 换算系数 (默认 1.0,
#                                    即加速度直接以 g 为单位发布; 设为 9.80665
#                                    时发布单位变回 m/s²)
#   --compressed_enable        True=每个 combined 帧发布 JPEG 压缩图
#                                    (/camera/*/combined/compressed; 默认 True)
#   --compressed_scale         压缩图降采样系数 0.5/1.0 (默认 1.0; 1.0 全幅走
#                                    NV12 直喂快路径 ~73ms 落进 100ms 网格, 0.5 半幅给 30fps 部署)
#   --jpeg_quality             JPEG 质量 1-100 (默认 85)
#
# 同步部署的其余配置固定写死不暴露: device=A1P、fps=10（帧挂雷达 100ms
# 网格）、timestamp_exposure_start=True（曝光起点对齐雷达）、native/rectify
# 双流均开启、拼接布局均 top_bottom。
# 其它 launch 参数（如网格目标相位 grid_phase_us）仍可不改脚本直接透传覆写。

source /opt/tros/humble/setup.bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/install/setup.bash"
export ROS_DOMAIN_ID=52
# .so 路径无需手写 export：source install/setup.bash 时包的 ament 钩子已把
# install/lib 前置进 LD_LIBRARY_PATH（部署的 libdstereocam/livox SDK 优先于系统旧库）。
# M1 插桩（测试期）：tracker 每 FSYNC 打印 count/dt/measured/period 一行，
# 野值拒绝另打 REJECTED 行；定位 IMU 戳 +2.1s 阶跃根因后关掉此行。
export DSC_TRACKER_FSYNC_DEBUG=0

odr=200                 # IMU output data rate, Hz
gravity=1.0             # IMU 加速度每 1g 对应的 m/s² 换算系数；默认 1.0 即单位 g，设 9.80665 则发布 m/s²
compressed_enable=True  # JPEG 压缩图发布（/camera/*/combined/compressed，供 FAST-LIVO2 等外部消费）
compressed_scale=1.0    # 压缩图降采样系数 0.5/1.0；1.0 全幅走 NV12 直喂快路径（~73ms 落 100ms 网格），0.5 半幅给 30fps 部署
jpeg_quality=85         # JPEG 质量 1-100
native_width=1088       # native eye width
native_height=1280      # native eye height (竖屏)
rectify_width=1088       # rectify eye width
rectify_height=1280      # rectify eye height

LAUNCH_ARGS=""
while [[ $# -gt 0 ]]; do
  case $1 in
    --odr) odr=$2; shift 2 ;;
    --gravity) gravity=$2; shift 2 ;;
    --compressed_enable) compressed_enable=$2; shift 2 ;;
    --compressed_scale) compressed_scale=$2; shift 2 ;;
    --jpeg_quality) jpeg_quality=$2; shift 2 ;;
    --native_width) native_width=$2; shift 2 ;;
    --native_height) native_height=$2; shift 2 ;;
    --rectify_width) rectify_width=$2; shift 2 ;;
    --rectify_height) rectify_height=$2; shift 2 ;;
    *) LAUNCH_ARGS="$LAUNCH_ARGS $1"; shift ;;   # 其余参数透传给 ros2 launch
  esac
done

exec ros2 launch dstereo_cam sync_all.launch.py \
  device:=A1P \
  fps:=10 \
  timestamp_exposure_start:=True \
  native_enable:=True \
  rectify_enable:=True \
  native_stitch:=top_bottom \
  rectify_stitch:=top_bottom \
  odr:="$odr" \
  gravity:="$gravity" \
  compressed_enable:="$compressed_enable" \
  compressed_scale:="$compressed_scale" \
  jpeg_quality:="$jpeg_quality" \
  native_width:="$native_width" \
  native_height:="$native_height" \
  rectify_width:="$rectify_width" \
  rectify_height:="$rectify_height" \
  $LAUNCH_ARGS