#!/bin/bash
#
# RDK X5 相机↔雷达时间戳同步观察节点（sync_check_node）。
# message_filters::ApproximateTime 把两条 10 Hz 流逐对同步，每配上一对
# 打印一行：img 戳、lidar 戳、delta=图戳−雷达戳（ms）。不做统计、不设
# 阈值，持续打印，操作者直接看戳差并自行判断。
#
# 前置：在另一个终端先起整个同步栈（./run_sync_all.sh）。本脚本只拉
# 观察节点，可随时独立启停，不影响相机/雷达节点。
#
# 用法:
#   ./run_sync_check.sh
#
# 话题取 sync_check.launch.py 的 launch 默认值（同步部署配置）：
#   image_topic=/camera/native/combined  lidar_topic=/livox/lidar
# 如需改话题，直接跑
#   ros2 launch dstereo_cam sync_check.launch.py image_topic:=/xxx

source /opt/tros/humble/setup.bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/install/setup.bash"
export ROS_DOMAIN_ID=52
# .so 路径无需手写 export：source install/setup.bash 时包的 ament 钩子已把
# install/lib 前置进 LD_LIBRARY_PATH（部署的 libdstereocam/livox SDK 优先于系统旧库）。

ros2 launch dstereo_cam sync_check.launch.py