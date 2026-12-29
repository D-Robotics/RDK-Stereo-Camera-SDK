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
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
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
constexpr std::chrono::milliseconds kCameraPeriod(1);
constexpr std::chrono::milliseconds kImuPeriod(2);
// Publish-rate log cadence, matching livox_ros_driver2's FPS line.
// 发布频率日志周期，与 livox_ros_driver2 的 FPS 行一致。
constexpr int kFpsLogIntervalSec = 5;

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
  DstereoCamNode();
  ~DstereoCamNode() override;

  void start();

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
  };

  void read_parameters();
  void open_device();
  void read_calibration();
  void create_publishers();
  void publish_static_transforms();

  void camera_callback();
  void imu_callback();
  void log_fps();
  void publish_stream(Stream & stream);
  void release_stream(Stream & stream);

  sensor_msgs::msg::CameraInfo camera_info_for(
    const Stream & stream, bool left_eye, const rclcpp::Time & stamp) const;

  rclcpp::Time device_stamp(uint64_t device_nanoseconds);

  std::string device_model_;
  std::string eeprom_file_;
  uint32_t fps_ = 30;
  uint32_t odr_ = 200;
  // m/s^2 per 1 g for the accelerometer output; 1.0 publishes in g units.
  // 加速度计每 1g 对应的 m/s² 换算系数；设为 1.0 时输出单位为 g。
  double gravity_ = 9.80665;
  bool timestamp_exposure_start_ = false;
  bool grid_lock_ = false;
  int64_t grid_phase_us_ = 0;
  int64_t grid_latency_us_ = -1;
  dsc_stereo_layout_t native_layout_ = DSC_STEREO_LAYOUT_NONE;
  dsc_stereo_layout_t rectify_layout_ = DSC_STEREO_LAYOUT_NONE;

  dsc_device_t * device_ = nullptr;
  bool started_ = false;
  bool imu_present_ = false;
  std::string imu_name_; /**< Model probed via WHO_AM_I at dsc_init, e.g. ICM-42607-C. dsc_init 时经 WHO_AM_I 探测出的型号名，如 ICM-42607-C。 */
  bool calibrated_ = false;

  dsc_calibration_t native_calibration_ = {};
  dsc_calibration_t rectify_calibration_ = {};
  bool native_calibration_valid_ = false;
  bool rectify_calibration_valid_ = false;

  bool stamp_offset_valid_ = false;
  int64_t stamp_offset_ns_ = 0;

  Stream streams_[kStreams];

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr camera_timer_;
  rclcpp::TimerBase::SharedPtr imu_timer_;
  rclcpp::TimerBase::SharedPtr fps_timer_;
  // Per-interval publish counters feeding log_fps(); atomic in case the node
  // ever runs on a multi-threaded executor. 供 log_fps() 用的每周期发布计数；
  // 原子类型以兼容多线程执行器。
  std::atomic<uint64_t> stream_publish_count_[kStreams]{};
  std::atomic<uint64_t> imu_publish_count_{0};
};

DstereoCamNode::DstereoCamNode()
: rclcpp::Node(kNodeName)
{
  read_parameters();
  open_device();
  read_calibration();
  create_publishers();
  publish_static_transforms();

  // Present prints the probed model name so a working IMU is distinguishable
  // from a failed probe at a glance in logs.
  // 存在时打印探测出的型号名，日志里一眼可区分「探测成功（带型号）」与「探测失败」。
  const std::string imu_desc =
      imu_present_ ? ("present (" + imu_name_ + ")") : "absent";
  RCLCPP_INFO(
    get_logger(), "device %s, eeprom %s, calibration %s, IMU %s",
    device_model_.c_str(),
    eeprom_file_.empty() ? "hardware" : eeprom_file_.c_str(),
    calibrated_ ? "loaded" : "unavailable",
    imu_desc.c_str());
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
  gravity_ = declare_parameter<double>("gravity", 9.80665);
  RCLCPP_INFO(get_logger(), "IMU accel gravity constant: %.6g m/s^2 per 1 g", gravity_);
  timestamp_exposure_start_ = declare_parameter<bool>("timestamp_exposure_start", false);
  RCLCPP_INFO(get_logger(), "image timestamp semantics: %s",
              timestamp_exposure_start_ ? "exposure start" : "mid-exposure");
  grid_lock_ = declare_parameter<bool>("grid_lock", false);
  grid_phase_us_ = declare_parameter<int64_t>("grid_phase_us", 0);
  grid_latency_us_ = declare_parameter<int64_t>("grid_latency_us", -1);
  if (grid_lock_) {
    const std::string latency_desc =
        grid_latency_us_ < 0 ? "auto" : std::to_string(grid_latency_us_);
    RCLCPP_INFO(get_logger(),
                "grid phase servo enabled: target %lld us on the 100 ms grid, latency seed %s",
                static_cast<long long>(grid_phase_us_),
                latency_desc.c_str());
  }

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
  config.camera_config.timestamp_exposure_start = timestamp_exposure_start_;
  config.camera_config.grid_lock = grid_lock_;
  config.camera_config.grid_phase_us = grid_phase_us_;
  config.camera_config.grid_latency_us = grid_latency_us_;
  config.imu_config.gravity = gravity_;

  if (!streams_[0].enabled) {
    dsc_config_t raw_config = dstereo_cam_config_from_define(
      device_model_.c_str(), eeprom_file_.empty() ? nullptr : eeprom_file_.c_str(),
      true, streams_[0].width, streams_[0].height,
      false, 0, 0, fps_, odr_,
      static_cast<int>(DSC_STEREO_LAYOUT_NONE),
      static_cast<int>(DSC_STEREO_LAYOUT_NONE));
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
  imu_name_ = imu_name != nullptr ? imu_name : "";
  imu_present_ = !imu_name_.empty();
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

rclcpp::Time DstereoCamNode::device_stamp(uint64_t device_nanoseconds)
{
  if (!stamp_offset_valid_) {
    stamp_offset_ns_ = now().nanoseconds() - static_cast<int64_t>(device_nanoseconds);
    stamp_offset_valid_ = true;
    if (std::getenv("DSC_NODE_STAMP_DEBUG")) {
      printf("[ds-lock] device_ts=%llu now=%lld offset=%lld (%.3f ms)\n",
             static_cast<unsigned long long>(device_nanoseconds),
             static_cast<long long>(now().nanoseconds()),
             static_cast<long long>(stamp_offset_ns_),
             static_cast<double>(stamp_offset_ns_) / 1e6);
      fflush(stdout);
    }
  }
  return rclcpp::Time(static_cast<int64_t>(device_nanoseconds) + stamp_offset_ns_);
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
  // The core shifted the boot-epoch latch into the PTP-disciplined system
  // clock domain ONLY when the grid servo's anchor-pair calibration ran
  // (RDKX5, grid_lock=true, flag comes back per frame). Then publish
  // verbatim: device_stamp() would add a session-constant trigger-to-publish
  // offset (~18 ms) that pushes every image stamp off the 100 ms grid. Every
  // other path (no grid servo, or pipelines without wall mapping) keeps the
  // boot-epoch latch and goes through device_stamp(), which stays consistent
  // with the IMU path. 内核只在网格伺服的锚点对校准运行过时（RDKX5、
  // grid_lock=true，标志随帧回传）把开机纪元门闩平移进 PTP 纪律系统钟域，
  // 此时原样直发——device_stamp() 会叠加一个会话常量的触发→发布偏移
  // （~18ms），把每帧图像戳推离 100ms 网格。其余路径（未开网格伺服，或无
  // 墙上映射的平台）仍是开机纪元门闩，走 device_stamp()，与 IMU 路径保持
  // 一致。
  const rclcpp::Time stamp =
      stream.left.wall_domain
          ? rclcpp::Time(static_cast<int64_t>(stream.left.timestamp_ns))
          : device_stamp(stream.left.timestamp_ns);

  if (stream.calibrated) {
    stream.left_info_publisher->publish(camera_info_for(stream, true, stamp));
    stream.right_info_publisher->publish(camera_info_for(stream, false, stamp));
  }

  if (stream.stitched) {
    stream.combined_publisher->publish(
      make_image(stream.combined, "nv12", nv12_size(stream.combined),
        stream.left_frame, stamp));
  }
  stream.left_publisher->publish(
    make_image(stream.left, "nv12", nv12_size(stream.left), stream.left_frame, stamp));
  stream.right_publisher->publish(
    make_image(stream.right, "nv12", nv12_size(stream.right), stream.right_frame, stamp));
}

void DstereoCamNode::camera_callback()
{
  for (auto & stream : streams_) {
    if (!stream.enabled) {
      continue;
    }
    if (!stream.has_pair && dsc_available_frames(device_, stream.type) > 0) {
      stream.has_pair =
        dsc_get_frame_nv12(device_, stream.type, &stream.left, &stream.right) == DSC_OK;
    }
    if (stream.stitched && !stream.has_combined &&
      dsc_available_stereo_frames(device_, stream.type) > 0)
    {
      stream.has_combined =
        dsc_get_stereo_frame_nv12(device_, stream.type, &stream.combined) == DSC_OK;
    }
    if (!stream.has_pair) {
      continue;
    }
    if (stream.stitched && !stream.has_combined) {
      continue;
    }
    publish_stream(stream);
    ++stream_publish_count_[&stream - &streams_[0]];
    release_stream(stream);
  }
}

void DstereoCamNode::imu_callback()
{
  if (!imu_present_ || dsc_available_imu(device_) <= 0) {
    return;
  }

  dsc_imu_packet_t packet = {};
  if (dsc_get_imu_packet(device_, &packet) != DSC_OK) {
    return;
  }

  static bool first_imu_logged = false;
  if (!first_imu_logged && std::getenv("DSC_NODE_STAMP_DEBUG")) {
    first_imu_logged = true;
    printf("[imu-first] raw ts=%llu\n",
           static_cast<unsigned long long>(packet.timestamp_ns));
    fflush(stdout);
  }

  sensor_msgs::msg::Imu message;
  message.header.stamp = device_stamp(packet.timestamp_ns);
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
  ++imu_publish_count_;
}

void DstereoCamNode::log_fps()
{
  // Publish-rate observability, mirroring livox_ros_driver2's 5 s FPS line:
  // rate = count since the previous line / interval. Disabled streams and an
  // absent IMU are simply left out of the line.
  // 发布频率观察，仿 livox_ros_driver2 每 5 秒一行：Hz = 本周期发布数 / 周期，
  // 未开启的流与不存在 IMU 时对应字段不打印。
  std::string line;
  for (std::size_t i = 0; i < kStreams; ++i) {
    if (!streams_[i].enabled) {
      continue;
    }
    const double hz = static_cast<double>(stream_publish_count_[i].exchange(0))
                      / kFpsLogIntervalSec;
    char part[24];
    std::snprintf(part, sizeof(part), "%.1f Hz", hz);
    line += stream_name(streams_[i].type);
    line += " = ";
    line += part;
    line += ", ";
  }
  if (imu_present_) {
    const double hz = static_cast<double>(imu_publish_count_.exchange(0))
                      / kFpsLogIntervalSec;
    char part[24];
    std::snprintf(part, sizeof(part), "%.1f Hz", hz);
    line += "imu = ";
    line += part;
  } else if (!line.empty()) {
    line.erase(line.size() - 2);  // drop the trailing ", "
  }
  if (line.empty()) {
    return;
  }
  RCLCPP_INFO(get_logger(), "publish FPS: %s", line.c_str());
}

void DstereoCamNode::start()
{
  const dsc_err_t error = dsc_start(device_);
  if (error != DSC_OK) {
    throw std::runtime_error("dsc_start failed: " + std::to_string(static_cast<int>(error)));
  }
  started_ = true;

  camera_timer_ = create_wall_timer(kCameraPeriod, [this]() {camera_callback();});
  if (imu_present_) {
    imu_timer_ = create_wall_timer(kImuPeriod, [this]() {imu_callback();});
  }
  fps_timer_ = create_wall_timer(std::chrono::seconds(kFpsLogIntervalSec),
                                 [this]() {log_fps();});
}

DstereoCamNode::~DstereoCamNode()
{
  if (camera_timer_) {
    camera_timer_->cancel();
  }
  if (imu_timer_) {
    imu_timer_->cancel();
  }
  if (fps_timer_) {
    fps_timer_->cancel();
  }
  for (auto & stream : streams_) {
    release_stream(stream);
  }

  if (device_ != nullptr) {
    if (started_) {
      dsc_stop(device_);
    }
    dsc_deinit(device_);
    dsc_destroy(device_);
    device_ = nullptr;
  }
}

}  // namespace dstereo_cam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    auto node = std::make_shared<dstereo_cam::DstereoCamNode>();
    node->start();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("dstereo_cam"), "%s", error.what());
    status = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return status;
}
