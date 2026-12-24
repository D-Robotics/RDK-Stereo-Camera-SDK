// Camera<->LiDAR stamp sync observer (simplified).
//
// Subscribes to the camera's combined native image (/camera/native/combined)
// and the Livox LiDAR topic (/livox/lidar, CustomMsg) with
// message_filters::ApproximateTime, and prints the stamp delta for every
// matched pair:
//   delta = image_stamp - lidar_stamp
// Both streams run at 10 Hz on the same 100 ms trigger grid; the printed
// delta is a constant when the two streams are phase-aligned and its drift
// over time shows any clock-domain mismatch. No statistics, no thresholds:
// print every pair and let the operator judge.
//
// 相机↔雷达时间戳同步观察节点（简化版）：用 message_filters::ApproximateTime
// 同步订阅相机 combined native 图（/camera/native/combined）与雷达话题
// （/livox/lidar，CustomMsg），每配上一对就打印一次戳差
// Δ = 图戳 − 雷达戳。两流同为 10 Hz、同挂 100 ms 触发网格，相位对齐时 Δ 是
// 常数，随时间是否漂移即时钟域是否一致的直观证据。不做统计、不设阈值：
// 逐对打印，由操作者自行确认。

#include <cstdint>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

class SyncCheckNode : public rclcpp::Node
{
public:
    explicit SyncCheckNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Node("sync_check_node", options)
    {
        image_topic_ = declare_parameter("image_topic", "/camera/native/combined");
        lidar_topic_ = declare_parameter("lidar_topic", "/livox/lidar");

        image_sub_.subscribe(this, image_topic_);
        lidar_sub_.subscribe(this, lidar_topic_);

        sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
            SyncPolicy(10), image_sub_, lidar_sub_);
        sync_->registerCallback(std::bind(&SyncCheckNode::callback, this,
                                          std::placeholders::_1,
                                          std::placeholders::_2));

        RCLCPP_INFO(get_logger(), "stamp sync: %s <-> %s, printing delta per pair "
                    "(delta = image stamp - lidar stamp)",
                    image_topic_.c_str(), lidar_topic_.c_str());
    }

private:
    void callback(const sensor_msgs::msg::Image::ConstSharedPtr image,
                  const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr lidar)
    {
        const int64_t image_ns =
            static_cast<int64_t>(image->header.stamp.sec) * 1000000000LL +
            static_cast<int64_t>(image->header.stamp.nanosec);
        const int64_t lidar_ns =
            static_cast<int64_t>(lidar->header.stamp.sec) * 1000000000LL +
            static_cast<int64_t>(lidar->header.stamp.nanosec);
        const double delta_ms = static_cast<double>(image_ns - lidar_ns) / 1e6;

        RCLCPP_INFO(get_logger(), "[sync] img=%u.%09u lidar=%u.%09u delta=%+.3f ms",
                    image->header.stamp.sec, image->header.stamp.nanosec,
                    lidar->header.stamp.sec, lidar->header.stamp.nanosec,
                    delta_ms);
    }

    std::string image_topic_;
    std::string lidar_topic_;

    message_filters::Subscriber<sensor_msgs::msg::Image> image_sub_;
    message_filters::Subscriber<livox_ros_driver2::msg::CustomMsg> lidar_sub_;

    using SyncPolicy = message_filters::sync_policies::ApproximateTime<
        sensor_msgs::msg::Image, livox_ros_driver2::msg::CustomMsg>;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SyncCheckNode>());
    rclcpp::shutdown();
    return 0;
}