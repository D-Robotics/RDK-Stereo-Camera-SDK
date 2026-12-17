#!/bin/bash
#
# RDK S600 双目相机 (A1P) ROS2 节点启动脚本 (Jazzy)
# top_bottom = 左目在上、右目在下 (stereonet 输入约定)
#
# 用法:
#   ./run_dstereo_cam.sh
#   ./run_dstereo_cam.sh --camera_mode rect --stitch left_right
#   ./run_dstereo_cam.sh --output_width 544 --output_height 640 --fps 30
#   ./run_dstereo_cam.sh --rect_enable True --output_width 800 --output_height 600
#
# 参数 (均可省略, 用下方默认值):
#   --device --camera_mode --stitch --output_width --output_height --fps --odr
#   --rect_enable --publish_gray --image_topic --left_image_topic --right_image_topic
#   --imu_topic --timer_period_ms --frame_id --right_frame_id --imu_frame_id
#   --tuning_file --log_level
#
# --rect_enable True: 双读点。主话题 <image_topic> 发布读点B矫正图 (分辨率 =
#   output_width x output_height, 双目深度用, 帧 rect_frame_id), 读点A原生分辨率鱼眼图
#   (VIO 用, 帧 frame_id) 发布到 <image_topic>_native。相机参数逐目发布: 矫正流为
#   <image_topic>/left/camera_info 与 <image_topic>/right/camera_info, 原生流为
#   <image_topic>_native/left/camera_info 与 <image_topic>_native/right/camera_info。
# --rect_enable False (默认): 仅主话题按 output_width x output_height 输出, 不发布 _native 话题。

source /opt/ros/jazzy/setup.bash
source /root/zhikang.zeng/vslam/install/setup.bash
export ROS_DOMAIN_ID=97
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

device=A1P              # camera model: GS130W | GS130WI | A1 | A1P
camera_mode=resize      # resize (默认, 已验证) | rect (GDC矫正, S600上为ISP+GDC路径) | raw (须1088x1280)
stitch=top_bottom       # top_bottom (left on top) | bottom_top | left_right | right_left | none
output_width=576        # per-eye output width (rect_enable=True 时为读点B宽度)
output_height=320       # per-eye output height (rect_enable=True 时为读点B高度)
fps=50                  # camera frame rate
odr=200                 # IMU output data rate, Hz
rect_enable=True       # True = 双读点: A原生鱼眼(<image_topic>_native)+B矫正图(主话题); False = 单读点
ynr_enable=True       # YNR 降噪总开关 (插入 YNR 节点到 ISP 在线流 ch1)
ynr_2d_en=True        # 2D 空域降噪开关
ynr_3d_en=True        # 3D 时域降噪开关
publish_gray=False      # additionally publish per-frame mono8 images
image_topic=image_combine       # combined frame topic (stitch != none)
left_image_topic=image_left     # left-eye topic (stitch = none)
right_image_topic=image_right   # right-eye topic (stitch = none)
imu_topic=/imu_data     # IMU topic
timer_period_ms=1       # publish timer period, ms
frame_id=camera_link            # left / combined frame
right_frame_id=camera_right_link # right frame
imu_frame_id=imu_link   # IMU frame
tuning_file=            # ISP tuning lib: empty = platform preset, disable = none
log_level=INFO          # node log level

while [[ $# -gt 0 ]]; do
  case $1 in
    --device) device=$2; shift 2 ;;
    --camera_mode) camera_mode=$2; shift 2 ;;
    --stitch) stitch=$2; shift 2 ;;
    --output_width) output_width=$2; shift 2 ;;
    --output_height) output_height=$2; shift 2 ;;
    --fps) fps=$2; shift 2 ;;
    --odr) odr=$2; shift 2 ;;
    --rect_enable) rect_enable=$2; shift 2 ;;
    --ynr_enable) ynr_enable=$2; shift 2 ;;
    --ynr_2d_en) ynr_2d_en=$2; shift 2 ;;
    --ynr_3d_en) ynr_3d_en=$2; shift 2 ;;
    --publish_gray) publish_gray=$2; shift 2 ;;
    --image_topic) image_topic=$2; shift 2 ;;
    --left_image_topic) left_image_topic=$2; shift 2 ;;
    --right_image_topic) right_image_topic=$2; shift 2 ;;
    --imu_topic) imu_topic=$2; shift 2 ;;
    --timer_period_ms) timer_period_ms=$2; shift 2 ;;
    --frame_id) frame_id=$2; shift 2 ;;
    --right_frame_id) right_frame_id=$2; shift 2 ;;
    --imu_frame_id) imu_frame_id=$2; shift 2 ;;
    --tuning_file) tuning_file=$2; shift 2 ;;
    --log_level) log_level=$2; shift 2 ;;
    *) echo "unknown param: $1"; exit 1 ;;
  esac
done

TUNING_ARGS=""
[ -n "$tuning_file" ] && TUNING_ARGS="-p tuning_file:=$tuning_file"

exec ros2 run dstereo_cam dstereo_cam_node --ros-args \
-p device:=$device -p camera_mode:=$camera_mode -p stitch:=$stitch \
-p output_width:=$output_width -p output_height:=$output_height \
-p fps:=$fps -p odr:=$odr \
-p rect_enable:=$rect_enable \
-p ynr_enable:=$ynr_enable -p ynr_2d_en:=$ynr_2d_en -p ynr_3d_en:=$ynr_3d_en \
-p publish_gray:=$publish_gray \
-p image_topic:=$image_topic \
-p left_image_topic:=$left_image_topic -p right_image_topic:=$right_image_topic \
-p imu_topic:=$imu_topic \
-p timer_period_ms:=$timer_period_ms \
-p frame_id:=$frame_id -p right_frame_id:=$right_frame_id -p imu_frame_id:=$imu_frame_id \
$TUNING_ARGS \
--log-level $log_level
