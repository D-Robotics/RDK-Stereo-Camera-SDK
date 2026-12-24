#!/bin/bash
# Launch Livox Mid-360s lidar driver.
# Publishes customized pointcloud (CustomMsg) on /livox/lidar for pointcloud_web_viewer.
# PTP grandmaster + phc2sys run as systemd services (livox-ptp4l / livox-phc2sys).
source /opt/tros/humble/setup.bash
source /root/zhikang.zeng/mid360/install/setup.bash
export ROS_DOMAIN_ID=52

exec ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
  -p xfer_format:=1 \
  -p multi_topic:=0 \
  -p data_src:=0 \
  -p output_data_type:=0 \
  -p publish_freq:=10.0 \
  -p frame_id:=livox_frame \
  -p user_config_path:=/root/zhikang.zeng/mid360/install/share/livox_ros_driver2/config/MID360s_config.json \
  -p cmdline_input_bd_code:=livox0000000001
