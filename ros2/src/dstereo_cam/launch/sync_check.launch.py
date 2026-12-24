# Stamp-sync observer: run sync_check_node next to the running sync stack to
# watch the camera <-> LiDAR stamp delta. ApproximateTime pairs the two 10 Hz
# streams and every pair prints one line:
#   [sync] img=SEC.NSEC lidar=SEC.NSEC delta=+XX.XXX ms
# (delta = image stamp - lidar stamp). No statistics, no thresholds — read the
# printed delta yourself. It is a passive observer and can be started/stopped
# independently of the camera and LiDAR driver nodes.
#
# 时间戳同步观察节点：在已运行的同步栈旁拉起 sync_check_node，ApproximateTime
# 把两条 10 Hz 流逐对同步并打印戳差 Δ = 图戳 − 雷达戳。不做统计不设阈值，逐对
# 打印由操作者自行确认。它是只读观察者，可独立于相机/雷达驱动节点启停。
#
# 用法:
#   ros2 launch dstereo_cam sync_check.launch.py
# 覆盖默认话题:
#   ros2 launch dstereo_cam sync_check.launch.py \
#     image_topic:=/camera/native/combined lidar_topic:=/livox/lidar

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='dstereo_cam',
            executable='sync_check_node',
            name='sync_check_node',
            output='screen',
            parameters=[{
                # 相机 combined native 图话题（sensor_msgs/Image）。
                'image_topic': '/camera/native/combined',
                # 雷达话题（livox CustomMsg）。
                'lidar_topic': '/livox/lidar',
            }],
        ),
    ])