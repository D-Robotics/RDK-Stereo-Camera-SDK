/**
 * @file dstereo_cam_node.cpp
 * @brief ROS 2 node publishing the RDK stereo camera streams, calibration, TF, and IMU.
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <pthread.h>
#include <sched.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#ifdef DSTEREO_CAM_COMPONENT
#include "rclcpp_components/register_node_macro.hpp"
#endif
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

#include "dstereo_cam.h"
#include "config.h"

namespace dstereo_cam
{
namespace
{

// RELIABLE writer history depth doubles as the retransmit window: images need
// ~200 ms (10 frames at 50 Hz), IMU ~1 s (400 samples at 400 Hz).
constexpr int kImageQosDepth = 10;
constexpr int kImuQosDepth = 400;
constexpr std::size_t kStreams = 2;
// Upper bound of one blocking wait in the worker threads: a device that stops producing
// is noticed within this time, and shutdown joins within it too.
// 工作线程单次阻塞等待的上限：设备停止出流最迟在此时间内被发现，退出时 join 也最迟等这么久。
constexpr std::uint32_t kWaitTimeoutMs = 100;
// Only used when the library reports no kernel clock pair: camera stamps then share the
// IMU arrival-time offset, and frames wait this long for the IMU anchor.
constexpr std::chrono::seconds kAnchorWait(2);
// Consecutive frames without a kernel clock pair before the node rules the kernel anchor out.
constexpr std::uint32_t kNoKernelPairFrames = 3;

const char kNodeName[] = "dstereo_cam";

// Fixed frame names: the root, the two native cameras, the two rectified virtual
// cameras, and the IMU.
const char kRootFrame[] = "camera_link";
const char kNativeLeftFrame[] = "camera_left_link";
const char kNativeRightFrame[] = "camera_right_link";
const char kRectifyLeftFrame[] = "camera_rectify_left";
const char kRectifyRightFrame[] = "camera_rectify_right";
const char kImuFrame[] = "imu_link";

constexpr dsc_vflow_type_t kStreamTypes[kStreams] = {
  DSC_VFLOW_TYPE_NATIVE, DSC_VFLOW_TYPE_RECTIFY,
};

const char * stream_name(dsc_vflow_type_t type)
{
  return type == DSC_VFLOW_TYPE_NATIVE ? "native" : "rectify";
}

std::size_t nv12_size(const dsc_image_nv12_t & frame)
{
  return static_cast<std::size_t>(frame.width) * frame.height * 3 / 2;
}

template<typename T>
bool subscribed(const std::shared_ptr<T> & publisher)
{
  return publisher && publisher->get_subscription_count() > 0;
}

// Keep only the newest queued frame so an idle stream does not resume with stale frames.
void discard_older_frames(dsc_device_t * device, dsc_vflow_type_t type)
{
  while (dsc_available_frames(device, type) > 1) {
    dsc_image_nv12_t left = {};
    dsc_image_nv12_t right = {};
    if (dsc_get_frame_nv12(device, type, &left, &right) != DSC_OK) {
      break;
    }
    free(left.data);
    free(right.data);
  }
}

void discard_older_stereo_frames(dsc_device_t * device, dsc_vflow_type_t type)
{
  while (dsc_available_stereo_frames(device, type) > 1) {
    dsc_image_nv12_t frame = {};
    if (dsc_get_stereo_frame_nv12(device, type, &frame) != DSC_OK) {
      break;
    }
    free(frame.data);
  }
}

std::unique_ptr<sensor_msgs::msg::Image> make_image(
  const dsc_image_nv12_t & frame, const char * encoding, std::size_t size,
  const std::string & frame_id, const rclcpp::Time & stamp)
{
  auto image = std::make_unique<sensor_msgs::msg::Image>();
  image->header.stamp = stamp;
  image->header.frame_id = frame_id;
  image->height = frame.height;
  image->width = frame.width;
  image->encoding = encoding;
  image->is_bigendian = false;
  image->step = frame.width;
  image->data.resize(size);
  std::memcpy(image->data.data(), frame.data, size);
  return image;
}

geometry_msgs::msg::Quaternion quaternion_from_R(const double R[9])
{
  const double trace = R[0] + R[4] + R[8];
  double w = 0.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;

  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;
    w = 0.25 * s;
    x = (R[7] - R[5]) / s;
    y = (R[2] - R[6]) / s;
    z = (R[3] - R[1]) / s;
  } else if (R[0] > R[4] && R[0] > R[8]) {
    const double s = std::sqrt(1.0 + R[0] - R[4] - R[8]) * 2.0;
    w = (R[7] - R[5]) / s;
    x = 0.25 * s;
    y = (R[1] + R[3]) / s;
    z = (R[2] + R[6]) / s;
  } else if (R[4] > R[8]) {
    const double s = std::sqrt(1.0 + R[4] - R[0] - R[8]) * 2.0;
    w = (R[2] - R[6]) / s;
    x = (R[1] + R[3]) / s;
    y = 0.25 * s;
    z = (R[5] + R[7]) / s;
  } else {
    const double s = std::sqrt(1.0 + R[8] - R[0] - R[4]) * 2.0;
    w = (R[3] - R[1]) / s;
    x = (R[2] + R[6]) / s;
    y = (R[5] + R[7]) / s;
    z = 0.25 * s;
  }

  geometry_msgs::msg::Quaternion quaternion;
  quaternion.w = w;
  quaternion.x = x;
  quaternion.y = y;
  quaternion.z = z;
  return quaternion;
}

void transpose(const double R[9], double out[9])
{
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      out[row * 3 + col] = R[col * 3 + row];
    }
  }
}

void multiply(const double A[9], const double B[9], double out[9])
{
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      double sum = 0.0;
      for (int k = 0; k < 3; ++k) {
        sum += A[row * 3 + k] * B[k * 3 + col];
      }
      out[row * 3 + col] = sum;
    }
  }
}

void rotate(const double R[9], const double v[3], double out[3])
{
  for (int row = 0; row < 3; ++row) {
    out[row] = R[row * 3] * v[0] + R[row * 3 + 1] * v[1] + R[row * 3 + 2] * v[2];
  }
}

dsc_stereo_layout_t stitch_of(const std::string & stitch)
{
  if (stitch == "none") {return DSC_STEREO_LAYOUT_NONE;}
  if (stitch == "left_right") {return DSC_STEREO_LAYOUT_LEFT_RIGHT;}
  if (stitch == "right_left") {return DSC_STEREO_LAYOUT_RIGHT_LEFT;}
  if (stitch == "top_bottom") {return DSC_STEREO_LAYOUT_TOP_BOTTOM;}
  if (stitch == "bottom_top") {return DSC_STEREO_LAYOUT_BOTTOM_TOP;}
  throw std::invalid_argument(
          "stitch must be none, left_right, right_left, top_bottom, or bottom_top");
}

}  // namespace

/**
 * @brief Owns one SDK device and publishes its two streams and IMU.
 */
class DstereoCamNode : public rclcpp::Node
{
public:
  explicit DstereoCamNode(const rclcpp::NodeOptions & options);
  ~DstereoCamNode() override;

private:
  struct Stream {
    dsc_vflow_type_t type = DSC_VFLOW_TYPE_NATIVE;
    bool enabled = false;
    bool stitched = false;
    bool calibrated = false;
    uint32_t width = 0;
    uint32_t height = 0;
    const char * left_frame = "";
    const char * right_frame = "";

    std::string left_topic;
    std::string right_topic;
    std::string combined_topic;
    std::string left_info_topic;
    std::string right_info_topic;

    dsc_camera_intrinsics_t left_intrinsics = {};
    dsc_camera_intrinsics_t right_intrinsics = {};
    double baseline[3] = {0.0, 0.0, 0.0};

    bool has_pair = false;
    bool has_combined = false;
    dsc_image_nv12_t left = {};
    dsc_image_nv12_t right = {};
    dsc_image_nv12_t combined = {};

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_publisher;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr right_publisher;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr combined_publisher;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_publisher;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr right_info_publisher;

    bool pair_wanted() const
    {
      return subscribed(left_publisher) || subscribed(right_publisher);
    }
    bool combined_wanted() const
    {
      return stitched && subscribed(combined_publisher);
    }
    bool info_wanted() const
    {
      return subscribed(left_info_publisher) || subscribed(right_info_publisher);
    }
  };

  void start();
  void read_parameters();
  void open_device();
  void read_calibration();
  void create_publishers();
  void publish_static_transforms();

  void camera_callback();
  void imu_callback();
  // Block on the library until frames (frames = true) or IMU packets arrive, then run the callback.
  // 阻塞在库上直到有帧（frames = true）或 IMU 数据包到达，再调用对应的回调。
  void stream_loop(bool frames);
  void publish_imu(const dsc_imu_packet_t & packet, int64_t offset_ns);
  void publish_stream(Stream & stream);
  void release_stream(Stream & stream);

  sensor_msgs::msg::CameraInfo camera_info_for(
    const Stream & stream, bool left_eye, const rclcpp::Time & stamp) const;

  rclcpp::Time device_stamp(uint64_t device_nanoseconds) const;
  void anchor_on_arrival(uint64_t device_nanoseconds);
  void refine_stamp_offset(const dsc_image_nv12_t & frame);
  bool within_anchor_wait() const;

  std::string device_model_;
  std::string eeprom_file_;
  uint32_t fps_ = 30;
  uint32_t odr_ = 200;
  bool imu_fsync_falling_edge_ = false;
  dsc_stereo_layout_t native_layout_ = DSC_STEREO_LAYOUT_NONE;
  dsc_stereo_layout_t rectify_layout_ = DSC_STEREO_LAYOUT_NONE;

  dsc_device_t * device_ = nullptr;
  bool started_ = false;
  bool imu_present_ = false;
  bool calibrated_ = false;

  dsc_calibration_t native_calibration_ = {};
  dsc_calibration_t rectify_calibration_ = {};
  bool native_calibration_valid_ = false;
  bool rectify_calibration_valid_ = false;

  // Offset writers (camera and IMU threads) hold offset_mutex_; readers load lock-free.
  // Every stamp is device time plus this.
  // 写方（相机线程与 IMU 线程）持 offset_mutex_，读方无锁读取；所有时间戳都是设备时间加此偏移。
  std::mutex offset_mutex_;
  std::atomic<int64_t> stamp_offset_ns_{0};
  std::atomic<bool> time_anchored_{false};
  // False once the frames turned out to carry no kernel clock pair.
  std::atomic<bool> has_kernel_stamp_{true};
  std::uint32_t frames_without_kernel_pair_ = 0;
  std::vector<dsc_imu_packet_t> imu_batch_;
  std::chrono::steady_clock::time_point start_tp_;

  Stream streams_[kStreams];

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
  std::thread camera_thread_;
  std::thread imu_thread_;
  std::atomic<bool> running_{false};
};

DstereoCamNode::DstereoCamNode(const rclcpp::NodeOptions & options)
: rclcpp::Node(kNodeName, options)
{
  read_parameters();
  open_device();
  read_calibration();
  create_publishers();
  publish_static_transforms();
  start();

  RCLCPP_INFO(
    get_logger(), "device %s, eeprom %s, calibration %s, IMU %s",
    device_model_.c_str(),
    eeprom_file_.empty() ? "hardware" : eeprom_file_.c_str(),
    calibrated_ ? "loaded" : "unavailable",
    imu_present_ ? "present" : "absent");
  for (const auto & stream : streams_) {
    if (!stream.enabled) {
      continue;
    }
    RCLCPP_INFO(
      get_logger(), "%s stream %ux%u%s", stream_name(stream.type),
      stream.width, stream.height, stream.stitched ? " with stitch" : "");
  }
}

void DstereoCamNode::read_parameters()
{
  device_model_ = declare_parameter<std::string>("device", "GS130WI");
  eeprom_file_ = declare_parameter<std::string>("eeprom_file", "");
  native_layout_ = stitch_of(declare_parameter<std::string>("native_stitch", "none"));
  rectify_layout_ = stitch_of(declare_parameter<std::string>("rectify_stitch", "none"));
  fps_ = static_cast<uint32_t>(declare_parameter<int64_t>("fps", 30));
  odr_ = static_cast<uint32_t>(declare_parameter<int64_t>("odr", 200));
  imu_fsync_falling_edge_ = declare_parameter<bool>("imu_fsync_falling_edge", false);

  Stream & native = streams_[0];
  native.type = kStreamTypes[0];
  native.enabled = declare_parameter<bool>("native_enable", true);
  native.width = static_cast<uint32_t>(declare_parameter<int64_t>("native_width", 1088));
  native.height = static_cast<uint32_t>(declare_parameter<int64_t>("native_height", 1280));
  native.left_frame = kNativeLeftFrame;
  native.right_frame = kNativeRightFrame;

  Stream & rectify = streams_[1];
  rectify.type = kStreamTypes[1];
  rectify.enabled = declare_parameter<bool>("rectify_enable", true);
  rectify.width = static_cast<uint32_t>(declare_parameter<int64_t>("rectify_width", 1088));
  rectify.height = static_cast<uint32_t>(declare_parameter<int64_t>("rectify_height", 1280));
  rectify.left_frame = kRectifyLeftFrame;
  rectify.right_frame = kRectifyRightFrame;

  for (auto & stream : streams_) {
    stream.stitched = (stream.type == DSC_VFLOW_TYPE_NATIVE)
      ? native_layout_ != DSC_STEREO_LAYOUT_NONE
      : rectify_layout_ != DSC_STEREO_LAYOUT_NONE;
    const std::string base_topic = std::string("/camera/") + stream_name(stream.type);
    stream.left_topic = base_topic + "/left";
    stream.right_topic = base_topic + "/right";
    stream.combined_topic = base_topic + "/combined";
    stream.left_info_topic = stream.left_topic + "/camera_info";
    stream.right_info_topic = stream.right_topic + "/camera_info";
  }

  if (!native.enabled && !rectify.enabled) {
    throw std::invalid_argument("at least one stream must be enabled");
  }
  for (const auto & stream : streams_) {
    if (stream.enabled && (stream.width == 0 || stream.height == 0)) {
      throw std::invalid_argument("stream output size must be positive");
    }
  }
  if (fps_ == 0 || odr_ == 0) {
    throw std::invalid_argument("fps and odr must be positive");
  }
}

void DstereoCamNode::open_device()
{
  dsc_config_t config = dstereo_cam_config_from_define(
    device_model_.c_str(), eeprom_file_.empty() ? nullptr : eeprom_file_.c_str(),
    streams_[0].enabled, streams_[0].width, streams_[0].height,
    streams_[1].enabled, streams_[1].width, streams_[1].height,
    fps_, odr_,
    static_cast<int>(native_layout_), static_cast<int>(rectify_layout_));
  config.imu_config.fsync_falling_edge = imu_fsync_falling_edge_;

  if (!streams_[0].enabled) {
    dsc_config_t raw_config = dstereo_cam_config_from_define(
      device_model_.c_str(), eeprom_file_.empty() ? nullptr : eeprom_file_.c_str(),
      true, streams_[0].width, streams_[0].height,
      false, 0, 0, fps_, odr_,
      static_cast<int>(DSC_STEREO_LAYOUT_NONE),
      static_cast<int>(DSC_STEREO_LAYOUT_NONE));
    raw_config.imu_config.fsync_falling_edge = imu_fsync_falling_edge_;
    dsc_device_t * raw_device = dsc_create();
    if (raw_device != nullptr) {
      if (dsc_init(raw_device, &raw_config) == DSC_OK) {
        native_calibration_valid_ =
          dsc_get_calibration(raw_device, DSC_VFLOW_TYPE_NATIVE, &native_calibration_) == DSC_OK;
        dsc_deinit(raw_device);
      }
      dsc_destroy(raw_device);
    }
  }

  device_ = dsc_create();
  if (device_ == nullptr) {
    throw std::runtime_error("dsc_create failed");
  }

  const dsc_err_t error = dsc_init(device_, &config);
  if (error != DSC_OK) {
    dsc_destroy(device_);
    device_ = nullptr;
    throw std::runtime_error("dsc_init failed: " + std::to_string(static_cast<int>(error)));
  }

  const char * imu_name = dsc_get_imu_name(device_);
  imu_present_ = imu_name != nullptr && imu_name[0] != '\0';
  const char * eeprom_name = dsc_get_eeprom_name(device_);
  calibrated_ = eeprom_name != nullptr && eeprom_name[0] != '\0';
}

void DstereoCamNode::read_calibration()
{
  if (!calibrated_) {
    return;
  }

  if (streams_[0].enabled &&
    dsc_get_calibration(device_, DSC_VFLOW_TYPE_NATIVE, &native_calibration_) == DSC_OK)
  {
    native_calibration_valid_ = true;
  }
  if (streams_[1].enabled &&
    dsc_get_calibration(device_, DSC_VFLOW_TYPE_RECTIFY, &rectify_calibration_) == DSC_OK)
  {
    rectify_calibration_valid_ = true;
  }

  for (auto & stream : streams_) {
    if (!stream.enabled) {
      continue;
    }
    dsc_get_camera_intrinsics(
      device_, stream.type, DSC_CAMERA_LEFT_IDX, &stream.left_intrinsics);
    dsc_get_camera_intrinsics(
      device_, stream.type, DSC_CAMERA_RIGHT_IDX, &stream.right_intrinsics);
    dsc_get_relative_T(
      device_, stream.type, DSC_REF_CAMERA_LEFT, DSC_REF_CAMERA_RIGHT, stream.baseline);
    stream.calibrated = true;
  }
}

void DstereoCamNode::create_publishers()
{
  const rclcpp::QoS image_qos = rclcpp::QoS(rclcpp::KeepLast(kImageQosDepth));

  for (auto & stream : streams_) {
    if (!stream.enabled) {
      continue;
    }
    stream.left_publisher =
      create_publisher<sensor_msgs::msg::Image>(stream.left_topic, image_qos);
    stream.right_publisher =
      create_publisher<sensor_msgs::msg::Image>(stream.right_topic, image_qos);
    if (stream.stitched) {
      stream.combined_publisher =
        create_publisher<sensor_msgs::msg::Image>(stream.combined_topic, image_qos);
    }
    if (stream.calibrated) {
      stream.left_info_publisher =
        create_publisher<sensor_msgs::msg::CameraInfo>(stream.left_info_topic, image_qos);
      stream.right_info_publisher =
        create_publisher<sensor_msgs::msg::CameraInfo>(stream.right_info_topic, image_qos);
    }
  }

  if (imu_present_) {
    imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(
      "/imu", rclcpp::QoS(rclcpp::KeepLast(kImuQosDepth)));
  }
}

void DstereoCamNode::publish_static_transforms()
{
  tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);

  const rclcpp::Time stamp = now();
  std::vector<geometry_msgs::msg::TransformStamped> transforms;

  const double identity[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  const double zero[3] = {0.0, 0.0, 0.0};
  auto add_transform = [&](const char * parent, const char * child,
      const double parent_R[9], const double parent_T[3],
      const double child_R[9], const double child_T[3]) {
      double parent_Rt[9];
      double R[9];
      double T[3];
      double delta[3];
      transpose(parent_R, parent_Rt);
      multiply(parent_Rt, child_R, R);
      for (int i = 0; i < 3; ++i) {
        delta[i] = child_T[i] - parent_T[i];
      }
      rotate(parent_Rt, delta, T);

      geometry_msgs::msg::TransformStamped transform;
      transform.header.stamp = stamp;
      transform.header.frame_id = parent;
      transform.child_frame_id = child;
      transform.transform.translation.x = T[0];
      transform.transform.translation.y = T[1];
      transform.transform.translation.z = T[2];
      transform.transform.rotation = quaternion_from_R(R);
      transforms.push_back(transform);
    };

  if (streams_[0].enabled) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = kRootFrame;
    transform.child_frame_id = kNativeLeftFrame;
    transform.transform.translation.x = zero[0];
    transform.transform.translation.y = zero[1];
    transform.transform.translation.z = zero[2];
    transform.transform.rotation = quaternion_from_R(identity);
    transforms.push_back(transform);
  }

  if (native_calibration_valid_) {
    const dsc_calibration_t & left = native_calibration_;
    if (streams_[0].enabled) {
      add_transform(kNativeLeftFrame, kNativeRightFrame,
        left.camera_left_R, left.camera_left_T,
        left.camera_right_R, left.camera_right_T);
    }
    if (streams_[1].enabled && rectify_calibration_valid_) {
      add_transform(kRootFrame, kRectifyLeftFrame,
        left.camera_left_R, left.camera_left_T,
        rectify_calibration_.camera_left_R, rectify_calibration_.camera_left_T);
      add_transform(kRectifyLeftFrame, kRectifyRightFrame,
        rectify_calibration_.camera_left_R, rectify_calibration_.camera_left_T,
        rectify_calibration_.camera_right_R, rectify_calibration_.camera_right_T);
    }
    if (imu_present_) {
      add_transform(kRootFrame, kImuFrame,
        left.camera_left_R, left.camera_left_T,
        left.imu_R, left.imu_T);
    }
  }

  tf_broadcaster_->sendTransform(transforms);
}

rclcpp::Time DstereoCamNode::device_stamp(uint64_t device_nanoseconds) const
{
  return rclcpp::Time(
    static_cast<int64_t>(device_nanoseconds) + stamp_offset_ns_.load(std::memory_order_acquire));
}

void DstereoCamNode::anchor_on_arrival(uint64_t device_nanoseconds)
{
  // Arrival-time anchor, used only when the frames carry no kernel clock pair: the age of
  // the newest sample is then the only lag the stamps carry. 到达时刻锚定，仅在帧不带
  // 内核钟对时使用；此时时间戳含有的延迟只有最新采样距到达时刻的时差。
  std::lock_guard<std::mutex> lock(offset_mutex_);
  if (time_anchored_.load(std::memory_order_acquire)) {
    return;
  }
  stamp_offset_ns_.store(
    now().nanoseconds() - static_cast<int64_t>(device_nanoseconds), std::memory_order_release);
  time_anchored_.store(true, std::memory_order_release);
  RCLCPP_INFO(get_logger(), "clock offset anchored on arrival time");
}

void DstereoCamNode::refine_stamp_offset(const dsc_image_nv12_t & frame)
{
  const int64_t candidate =
    static_cast<int64_t>(frame.sys_timestamp_ns) - static_cast<int64_t>(frame.timestamp_ns);
  std::lock_guard<std::mutex> lock(offset_mutex_);
  if (!time_anchored_.load(std::memory_order_acquire)) {
    // A frame with a pair proves the library reports them, even after a pairless start.
    // 带时钟对的帧说明库会上报，即使开头几帧没有。
    has_kernel_stamp_.store(true, std::memory_order_release);
    stamp_offset_ns_.store(candidate, std::memory_order_release);
    time_anchored_.store(true, std::memory_order_release);
    RCLCPP_INFO_ONCE(
      get_logger(), "clock offset anchored on the kernel clock pair reported with frames");
    return;
  }
  if (!has_kernel_stamp_.load(std::memory_order_acquire)) {
    return;
  }
  // The kernel reads its clock a few microseconds after the hardware latches tv and never
  // before, so the smallest difference seen so far is the closest to the true clock offset.
  // 内核读钟总是晚于硬件锁存 tv 几微秒、不会更早，因此见到的最小差值最接近真实钟差。
  const int64_t current = stamp_offset_ns_.load(std::memory_order_acquire);
  if (candidate >= current) {
    return;
  }
  stamp_offset_ns_.store(candidate, std::memory_order_release);
  if (within_anchor_wait()) {
    RCLCPP_INFO(get_logger(), "clock offset lowered by %lld ns",
      static_cast<long long>(current - candidate));
  }
}

bool DstereoCamNode::within_anchor_wait() const
{
  return std::chrono::steady_clock::now() - start_tp_ < kAnchorWait;
}

void DstereoCamNode::release_stream(Stream & stream)
{
  free(stream.left.data);
  free(stream.right.data);
  free(stream.combined.data);
  stream.left = dsc_image_nv12_t{};
  stream.right = dsc_image_nv12_t{};
  stream.combined = dsc_image_nv12_t{};
  stream.has_pair = false;
  stream.has_combined = false;
}

sensor_msgs::msg::CameraInfo DstereoCamNode::camera_info_for(
  const Stream & stream, bool left_eye, const rclcpp::Time & stamp) const
{
  const dsc_camera_intrinsics_t & intrinsics =
    left_eye ? stream.left_intrinsics : stream.right_intrinsics;

  sensor_msgs::msg::CameraInfo info;
  info.header.stamp = stamp;
  info.header.frame_id = left_eye ? stream.left_frame : stream.right_frame;
  info.width = stream.width;
  info.height = stream.height;
  info.distortion_model =
    intrinsics.dist_model == DSC_DIST_FISHEYE ? "equidistant" : "plumb_bob";
  for (std::size_t i = 0; i < 9; ++i) {
    info.k[i] = intrinsics.K[i];
  }
  info.d.assign(intrinsics.dist_coeffs, intrinsics.dist_coeffs + 8);
  info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};

  const double baseline_x = left_eye ? 0.0 :
    intrinsics.fx * stream.baseline[0] + intrinsics.cx * stream.baseline[2];
  info.p = {
    intrinsics.fx, 0.0, intrinsics.cx, baseline_x,
    0.0, intrinsics.fy, intrinsics.cy, 0.0,
    0.0, 0.0, 1.0, 0.0};
  return info;
}

void DstereoCamNode::publish_stream(Stream & stream)
{
  if (stream.left.sys_timestamp_ns != 0) {
    // With a kernel clock pair the kernel and camera clocks are read for the same instant,
    // so their difference is the pure offset and carries no arrival latency: the first frame
    // anchors on it, every later one may lower it. 带内核钟对时，内核钟与相机钟是同一瞬间
    // 的读数，两者之差即纯钟差，不含到达延迟：首帧据此锚定，之后的帧只可能把它压低。
    refine_stamp_offset(stream.left);
  } else if (!time_anchored_.load(std::memory_order_acquire)) {
    // One frame without a usable clock pair proves nothing; only a run of them means the
    // library reports none. The IMU then anchors on its newest sample; frames wait for that
    // during the startup window and anchor on their own arrival afterwards.
    // 单帧没有可用时钟对说明不了什么；连续多帧没有才说明库不上报。此后由 IMU 以最新采样
    // 锚定；图像在启动窗口内等它，窗口过后按自身到达时刻锚定。
    if (++frames_without_kernel_pair_ >= kNoKernelPairFrames) {
      has_kernel_stamp_.store(false, std::memory_order_release);
      RCLCPP_INFO_ONCE(
        get_logger(), "frames carry no sys_timestamp_ns; stamps anchored on arrival time");
    }
    if (has_kernel_stamp_.load(std::memory_order_acquire) || within_anchor_wait()) {
      return;
    }
    anchor_on_arrival(stream.left.timestamp_ns);
  }
  const rclcpp::Time stamp = device_stamp(stream.left.timestamp_ns);

  if (subscribed(stream.left_info_publisher)) {
    stream.left_info_publisher->publish(camera_info_for(stream, true, stamp));
  }
  if (subscribed(stream.right_info_publisher)) {
    stream.right_info_publisher->publish(camera_info_for(stream, false, stamp));
  }
  if (stream.combined_wanted()) {
    stream.combined_publisher->publish(
      make_image(stream.combined, "nv12", nv12_size(stream.combined),
        stream.left_frame, stamp));
  }
  if (subscribed(stream.left_publisher)) {
    stream.left_publisher->publish(
      make_image(stream.left, "nv12", nv12_size(stream.left), stream.left_frame, stamp));
  }
  if (subscribed(stream.right_publisher)) {
    stream.right_publisher->publish(
      make_image(stream.right, "nv12", nv12_size(stream.right), stream.right_frame, stamp));
  }
}

void DstereoCamNode::camera_callback()
{
  const bool anchored = time_anchored_.load(std::memory_order_acquire);
  // Without a kernel clock pair the offset is anchored on the newest IMU sample; frames
  // would otherwise anchor it on a FIFO-aged image. 没有内核钟对时，钟差锚定在最新 IMU
  // 采样上；否则图像会抢先按在队列里放旧了的帧锚定。
  if (!anchored && !has_kernel_stamp_.load(std::memory_order_acquire) && within_anchor_wait()) {
    return;
  }

  for (auto & stream : streams_) {
    if (!stream.enabled) {
      continue;
    }
    // camera_info needs the frame stamp, so the pair is fetched for it alone; the first
    // pair also anchors the clock offset that the IMU stamps wait for.
    const bool pair_wanted = stream.pair_wanted() || stream.info_wanted() || !anchored;
    const bool combined_wanted = stream.combined_wanted();
    if (!pair_wanted && !combined_wanted) {
      continue;
    }
    if (!stream.has_pair) {
      discard_older_frames(device_, stream.type);
      stream.has_pair = dsc_available_frames(device_, stream.type) > 0 &&
        dsc_get_frame_nv12(device_, stream.type, &stream.left, &stream.right) == DSC_OK;
    }
    if (combined_wanted && !stream.has_combined &&
      dsc_available_stereo_frames(device_, stream.type) > 0)
    {
      discard_older_stereo_frames(device_, stream.type);
      stream.has_combined =
        dsc_get_stereo_frame_nv12(device_, stream.type, &stream.combined) == DSC_OK;
    }
    if (!stream.has_pair || (combined_wanted && !stream.has_combined)) {
      continue;
    }
    publish_stream(stream);
    release_stream(stream);
  }
}

void DstereoCamNode::imu_callback()
{
  imu_batch_.clear();
  for (auto pending = dsc_available_imu(device_); pending > 0; --pending) {
    dsc_imu_packet_t packet = {};
    if (dsc_get_imu_packet(device_, &packet) != DSC_OK) {
      break;
    }
    imu_batch_.push_back(packet);
  }
  if (!time_anchored_.load(std::memory_order_acquire)) {
    // Samples before the offset is anchored cannot be mapped. With a kernel clock pair the
    // first frame anchors within a few tens of milliseconds; without one, or when no frame
    // shows up at all, the newest sample anchors and its age is the only lag the stamps carry.
    // 锚定之前的采样无法换算。有内核钟对时首帧几十毫秒内就会锚定；没有内核钟对、或始终
    // 没有帧时，用最新采样锚定，它距到达时刻的时差是时间戳唯一含有的延迟。
    if (has_kernel_stamp_.load(std::memory_order_acquire) && within_anchor_wait()) {
      return;
    }
    if (imu_batch_.empty()) {
      return;
    }
    anchor_on_arrival(imu_batch_.back().timestamp_ns);
  }
  // One offset per batch, so a lowering by the camera thread cannot reorder its samples.
  // 每批只取一次偏移，相机线程压低偏移时不会打乱批内样本的先后。
  const int64_t offset_ns = stamp_offset_ns_.load(std::memory_order_acquire);
  for (const auto & packet : imu_batch_) {
    publish_imu(packet, offset_ns);
  }
}

void DstereoCamNode::publish_imu(const dsc_imu_packet_t & packet, int64_t offset_ns)
{
  if (!subscribed(imu_publisher_)) {
    return;
  }

  sensor_msgs::msg::Imu message;
  message.header.stamp = rclcpp::Time(static_cast<int64_t>(packet.timestamp_ns) + offset_ns);
  message.header.frame_id = kImuFrame;
  message.orientation.w = 1.0;
  message.orientation_covariance[0] = -1.0;
  message.angular_velocity.x = packet.gyro[0];
  message.angular_velocity.y = packet.gyro[1];
  message.angular_velocity.z = packet.gyro[2];
  message.linear_acceleration.x = packet.accel[0];
  message.linear_acceleration.y = packet.accel[1];
  message.linear_acceleration.z = packet.accel[2];

  // No covariance estimate: -1 in the first element marks it as invalid.
  message.angular_velocity_covariance[0] = -1.0;
  message.linear_acceleration_covariance[0] = -1.0;
  imu_publisher_->publish(message);
}

void DstereoCamNode::start()
{
  const dsc_err_t error = dsc_start(device_);
  if (error != DSC_OK) {
    throw std::runtime_error("dsc_start failed: " + std::to_string(static_cast<int>(error)));
  }
  started_ = true;
  start_tp_ = std::chrono::steady_clock::now();

  // Each worker blocks in the library until its stream has data, instead of polling it
  // from a ROS timer. The executor keeps serving the node's parameter services.
  // 每个工作线程阻塞在库里等各自的流出数据，而不是用 ROS 定时器轮询。执行器只负责节点的参数服务。
  running_.store(true);
  camera_thread_ = std::thread([this]() {stream_loop(true);});
  if (imu_present_) {
    imu_thread_ = std::thread([this]() {stream_loop(false);});
  }
}

void DstereoCamNode::stream_loop(bool frames)
{
  if (!frames) {
    // SCHED_FIFO 50 for the IMU publish thread: wakeup delay does not
    // add to the sample's age.
    // IMU 发布线程用 SCHED_FIFO 50，避免唤醒延迟加到样本年龄上。
    sched_param sp{};
    sp.sched_priority = 50;
    (void)pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
  }
  const auto wait = frames ? dsc_wait_frames : dsc_wait_imu;
  const char * name = frames ? "frame" : "IMU";
  while (running_.load()) {
    const dsc_err_t error = wait(device_, kWaitTimeoutMs);
    if (error == DSC_TIMEOUT) {
      continue;
    }
    if (error != DSC_OK) {
      // Faults stay latched until deinit(), so there is nothing to retry.
      // 故障会保留到 deinit()，重试没有意义。
      if (running_.load()) {
        RCLCPP_ERROR(get_logger(), "%s stream ended: wait returned %d", name, error);
      }
      break;
    }
    if (frames) {
      camera_callback();
    } else {
      imu_callback();
    }
  }
}

DstereoCamNode::~DstereoCamNode()
{
  running_.store(false);
  if (started_) {
    // Also wakes both workers, which then see the device closed and leave their loop.
    // 同时唤醒两个工作线程，它们随即发现设备已关闭并退出循环。
    dsc_stop(device_);
  }
  if (camera_thread_.joinable()) {
    camera_thread_.join();
  }
  if (imu_thread_.joinable()) {
    imu_thread_.join();
  }
  for (auto & stream : streams_) {
    release_stream(stream);
  }

  if (device_ != nullptr) {
    dsc_deinit(device_);
    dsc_destroy(device_);
    device_ = nullptr;
  }
}

}  // namespace dstereo_cam

#ifdef DSTEREO_CAM_COMPONENT
RCLCPP_COMPONENTS_REGISTER_NODE(dstereo_cam::DstereoCamNode)
#endif

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    auto node = std::make_shared<dstereo_cam::DstereoCamNode>(rclcpp::NodeOptions());
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("dstereo_cam"), "%s", error.what());
    status = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return status;
}
