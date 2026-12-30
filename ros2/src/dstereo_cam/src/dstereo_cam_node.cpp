/**
 * @file dstereo_cam_node.cpp
 * @brief ROS 2 node publishing the RDK stereo camera streams, calibration, TF, and IMU.
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#ifdef DSC_HAVE_TURBOJPEG
#include <turbojpeg.h>
#endif

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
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
    std::string compressed_topic;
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
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_publisher;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_publisher;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr right_info_publisher;
  };

  // 压缩路径每流上下文（定义在下方成员区；此处前向声明供方法签名使用）
  struct JpegCtx;

  void read_parameters();
  void open_device();
  void read_calibration();
  void create_publishers();
  void publish_static_transforms();

  void camera_callback();
  void imu_callback();
  void log_fps();
  void publish_stream(Stream & stream);
  void stage_compressed(const Stream & stream, const rclcpp::Time & stamp);
  void jpeg_worker(std::size_t index);
  void jpeg_encode_publish(const Stream & stream, JpegCtx & ctx,
                           uint32_t width, uint32_t height,
                           const rclcpp::Time & stamp);
  void release_stream(Stream & stream);

  sensor_msgs::msg::CameraInfo camera_info_for(
    const Stream & stream, bool left_eye, const rclcpp::Time & stamp) const;

  rclcpp::Time device_stamp(uint64_t device_nanoseconds);

  std::string device_model_;
  std::string eeprom_file_;
  // ISP tuning file name for the sensor effect library; empty passes "disable"
  // and the driver loads its default tuning (sc132gs_tuning.json on RDK X5).
  // 传感器效果库的 ISP tuning 文件名；空串传 "disable"，由驱动回退默认档
  // （RDK X5 上为 sc132gs_tuning.json）。
  std::string tuning_file_;
  uint32_t fps_ = 30;
  uint32_t odr_ = 200;
  // m/s^2 per 1 g for the accelerometer output; 1.0 publishes in g units.
  // 加速度计每 1g 对应的 m/s² 换算系数；设为 1.0 时输出单位为 g。
  double gravity_ = 9.80665;
  // JPEG-compressed copies of the combined images for feature extractors
  // (e.g. FAST-LIVO2), whose compressed callback decodes anything but whose
  // raw path rejects the NV12 topics. scale 1.0 feeds turbojpeg directly
  // from the NV12 planes (~73 ms on the X5 A55, inside the 100 ms grid at
  // 10 Hz source); scale 0.5 keeps the 2x2 box BGR downscale for 30 Hz
  // source. combined 图的 JPEG 压缩副本（供 FAST-LIVO2 等特征提取器——其
  // 压缩回调任意格式可解，原始路径却读不了 NV12 话题）。scale 1.0 走 NV12
  // 平面直喂 turbojpeg 快路径（X5 A55 上 ~73ms，10Hz 源下落在 100ms 网格
  // 内）；0.5 保留 2x2 箱式 BGR 降采样，给 30Hz 源用。
  bool compressed_enable_ = false;
  double compressed_scale_ = 0.5;  // 0.5 or 1.0
  int jpeg_quality_ = 85;
  // The JPEG encode (~73 ms full-res / ~35 ms half on the X5 A55) must not
  // run inside the single-threaded executor: camera_callback owns the raw
  // publish latency and the IMU drain competes for the same thread. One
  // background worker per stream instead stages a memcpy per frame from the
  // callback (latest-frame slot; a busy worker just overwrites the slot) and
  // converts, encodes and publishes from its own thread, keeping the raw
  // streams and the IMU cadence untouched. JPEG 编码（X5 A55 全幅 ~73ms/
  // 半幅 ~35ms）不能跑在单线程执行器里：相机回调占据 raw 发布时延，IMU 排水
  // 与它同线程竞争。改为每流一个后台 worker：回调只做一次 memcpy 落槽
  // （最新帧槽，worker 忙时直接覆盖），转换/编码/发布都在 worker 线程，
  // raw 流与 IMU 节拍不受影响。
  struct JpegCtx {
    std::vector<unsigned char> slot;  // NV12 latest frame, ping-ponged with work
    std::vector<unsigned char> work;  // NV12 handed to the encode path
    std::vector<unsigned char> bgr;   // compressed_scale 0.5 conversion output
    std::vector<unsigned char> u_plane;  // scale 1.0 de-interleaved chroma
    std::vector<unsigned char> v_plane;
    std::vector<unsigned char> jpeg;  // encode output
    uint32_t width = 0;
    uint32_t height = 0;
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    bool pending = false;
#ifdef DSC_HAVE_TURBOJPEG
    // libjpeg 的 setjmp/longjmp 恢复机制不允许两个线程共用一个 handle：
    // 共享时并发编码会 longjmp 进已失效栈帧，glibc 直接 abort（板端实测
    // "longjmp causes uninitialized stack frame"）。每流独立 handle 根治。
    tjhandle handle = nullptr;
#endif
  };
  std::array<JpegCtx, kStreams> jpeg_ctxs_;
  std::array<std::thread, kStreams> jpeg_threads_;
  std::mutex jpeg_mutex_;
  std::condition_variable jpeg_cv_;
  bool jpeg_running_ = false;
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
#ifdef DSC_HAVE_TURBOJPEG
  if (compressed_enable_) {
    // One encoder thread per stream: each encodes its own staged frames, so
    // both streams hold the frame grid even though one full-res encode takes
    // ~73 ms. Each thread gets its own tjhandle — libjpeg's setjmp/longjmp
    // error path is not MT-safe, a shared handle aborts the process under
    // concurrent encodes. The dtor joins them all before the publishers go
    // away. 每流一个编码线程：各自编各自的入槽帧，单个全幅编码 ~73ms 时双流
    // 仍能都咬住帧网格。每线程独立 tjhandle（libjpeg 的 setjmp/longjmp 出错
    // 通路非线程安全，共享 handle 并发编码会整个进程 abort）。析构在发布器
    // 销毁前 join 全部线程。
    jpeg_running_ = true;
    for (std::size_t i = 0; i < kStreams; ++i) {
      jpeg_ctxs_[i].handle = tjInitCompress();
      if (jpeg_ctxs_[i].handle == nullptr) {
        throw std::runtime_error(std::string("tjInitCompress failed: ") + tjGetErrorStr());
      }
      jpeg_threads_[i] = std::thread([this, i] {jpeg_worker(i);});
    }
  }
#endif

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
  tuning_file_ = declare_parameter<std::string>("tuning_file", "");
  RCLCPP_INFO(get_logger(), "ISP tuning file: %s",
              tuning_file_.empty() ? "driver default" : tuning_file_.c_str());
  native_layout_ = stitch_of(declare_parameter<std::string>("native_stitch", "none"));
  rectify_layout_ = stitch_of(declare_parameter<std::string>("rectify_stitch", "none"));
  fps_ = static_cast<uint32_t>(declare_parameter<int64_t>("fps", 30));
  odr_ = static_cast<uint32_t>(declare_parameter<int64_t>("odr", 200));
  gravity_ = declare_parameter<double>("gravity", 9.80665);
  RCLCPP_INFO(get_logger(), "IMU accel gravity constant: %.6g m/s^2 per 1 g", gravity_);
  compressed_enable_ = declare_parameter<bool>("compressed_enable", false);
  compressed_scale_ = declare_parameter<double>("compressed_scale", 0.5);
  jpeg_quality_ = static_cast<int>(declare_parameter<int64_t>("jpeg_quality", 85));
  if (compressed_scale_ != 0.5 && compressed_scale_ != 1.0) {
    RCLCPP_WARN(get_logger(),
      "compressed_scale must be 0.5 or 1.0, got %.2f; using 0.5", compressed_scale_);
    compressed_scale_ = 0.5;
  }
  if (jpeg_quality_ < 1 || jpeg_quality_ > 100) {
    RCLCPP_WARN(get_logger(), "jpeg_quality out of range, got %d; using 85", jpeg_quality_);
    jpeg_quality_ = 85;
  }
  RCLCPP_INFO(get_logger(), "compressed publish: %s (scale %.2f, jpeg quality %d)",
    compressed_enable_ ? "enabled" : "disabled", compressed_scale_, jpeg_quality_);
#ifndef DSC_HAVE_TURBOJPEG
  if (compressed_enable_) {
    RCLCPP_WARN(get_logger(),
      "compressed publishing unavailable (this build has no turbojpeg), ignoring compressed_enable");
    compressed_enable_ = false;
  }
#endif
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
    stream.compressed_topic = stream.combined_topic + "/compressed";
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
  // Override the preset tuning: an empty parameter keeps the preset value
  // (NULL on RDK X5, i.e. "disable" -> the driver default tuning); a name such
  // as sc132gs_tuning_f2.0.json selects that effect file in the sensor library.
  // 覆盖预设 tuning：参数留空保持预设值（RDK X5 上为 NULL，即 "disable" ->
  // 驱动默认档）；填名（如 sc132gs_tuning_f2.0.json）则选择该效果库文件。
  if (!tuning_file_.empty()) {
    config.camera_config.tuning_file = tuning_file_.c_str();
  }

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
      if (compressed_enable_) {
        stream.compressed_publisher =
          create_publisher<sensor_msgs::msg::CompressedImage>(stream.compressed_topic, image_qos);
      }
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
  // Compressed copy stages last: the raw NV12 topics keep their priority in
  // the 100 ms frame grid, and the JPEG conversion/encode runs on a worker
  // thread outside the raw latency path. 压缩副本最后入槽：NV12 raw 话题在
  // 100ms 帧网格内的优先序不变，JPEG 转换/编码在 worker 线程、raw 路径之外。
  if (compressed_enable_ && stream.stitched) {
    stage_compressed(stream, stamp);
  }
}

void DstereoCamNode::stage_compressed(const Stream & stream, const rclcpp::Time & stamp)
{
#ifndef DSC_HAVE_TURBOJPEG
  (void)stream;
  (void)stamp;
#endif
#ifdef DSC_HAVE_TURBOJPEG
  // Copy the NV12 payload into the per-stream latest-frame slot; the camera
  // callback must stay cheap so the raw publishes and the IMU timer keep their
  // cadence. A slot still pending is simply overwritten (latest stamp wins,
  // which is exactly what FAST-LIVO2 consumes). 把 NV12 载荷拷进每流最新帧
  // 槽；相机回调必须保持轻量，raw 发布与 IMU 定时节拍才不被拖慢。槽里还有
  // 未处理的帧就直接覆盖（最新戳胜出，正是 FAST-LIVO2 要消费的）。
  JpegCtx & ctx = jpeg_ctxs_[&stream - &streams_[0]];
  const std::size_t nv12 = nv12_size(stream.combined);
  {
    std::lock_guard<std::mutex> lock(jpeg_mutex_);
    if (ctx.slot.size() < nv12) {
      ctx.slot.resize(nv12);
    }
    std::memcpy(ctx.slot.data(), stream.combined.data, nv12);
    ctx.width = stream.combined.width;
    ctx.height = stream.combined.height;
    ctx.stamp = stamp;
    ctx.pending = true;
  }
  jpeg_cv_.notify_all();
#endif
}

void DstereoCamNode::jpeg_worker(std::size_t index)
{
  JpegCtx & ctx = jpeg_ctxs_[index];
  while (true) {
    std::unique_lock<std::mutex> lock(jpeg_mutex_);
    jpeg_cv_.wait(lock, [this, &ctx] { return !jpeg_running_ || ctx.pending; });
    if (!jpeg_running_) {
      return;
    }
    // Hand the slot buffer to the worker and leave ours behind in the slot for
    // the next stage; both keep their capacity, so no allocation in steady
    // state. 槽里的缓冲交给 worker，worker 手头的留在槽里给下一帧用；两边
    // 容量都不丢，稳态零分配。
    ctx.slot.swap(ctx.work);
    const uint32_t width = ctx.width;
    const uint32_t height = ctx.height;
    const rclcpp::Time stamp = ctx.stamp;
    ctx.pending = false;
    lock.unlock();

    jpeg_encode_publish(streams_[index], ctx, width, height, stamp);
  }
}

void DstereoCamNode::jpeg_encode_publish(const Stream & stream, JpegCtx & ctx,
                                         uint32_t width, uint32_t height,
                                         const rclcpp::Time & stamp)
{
#ifndef DSC_HAVE_TURBOJPEG
  (void)stream;
  (void)ctx;
  (void)width;
  (void)height;
  (void)stamp;
#endif
#ifdef DSC_HAVE_TURBOJPEG
  const auto time0 = std::chrono::steady_clock::now();
  const uint8_t * nv12 = ctx.work.data();
  uint32_t out_w = width;
  uint32_t out_h = height;
  unsigned long out_size = 0;
  unsigned char * jpeg_out = nullptr;

  if (compressed_scale_ == 0.5) {
    out_w = width / 2;
    out_h = height / 2;
    // NV12 -> BGR8, ITU-R BT.601 full-range coefficients: the 2x2 box merges
    // each luma block with its shared chroma pair, so the downscale and the
    // color conversion happen in one pass. This is what keeps two streams of
    // a 30 fps source inside one frame period. NV12 -> BGR8（BT.601 全范围
    // 系数）：2x2 箱式把亮度块与共享色度对一次合并，降采样与颜色转换一趟
    // 完成；30fps 源的双流靠它才落进单帧周期。
    const std::size_t bgr_size = static_cast<std::size_t>(out_w) * out_h * 3;
    if (ctx.bgr.size() < bgr_size) {
      ctx.bgr.resize(bgr_size);
    }
    const uint8_t * y_plane = nv12;
    const uint8_t * uv_plane = nv12 + static_cast<std::size_t>(width) * height;
    uint8_t * dst = ctx.bgr.data();
    const auto clamp8 = [](int v) {
      return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
    };
    for (uint32_t oy = 0; oy < out_h; ++oy) {
      const uint32_t py0 = oy * 2;
      const uint8_t * y0 = y_plane + static_cast<std::size_t>(py0) * width;
      const uint8_t * y1 = y0 + width;
      const uint8_t * uv_row = uv_plane + static_cast<std::size_t>(py0 / 2) * width;
      uint8_t * row_out = dst + static_cast<std::size_t>(oy) * out_w * 3;
      for (uint32_t ox = 0; ox < out_w; ++ox) {
        const uint32_t x2 = ox * 2;
        const int yy = (y0[x2] + y0[x2 + 1] + y1[x2] + y1[x2 + 1]) / 4;
        // Chroma column j = x2 / 2 covers luma 2j, 2j+1; the interleaved
        // NV12 chroma byte offset is 2j = x2 (x2 is always even here).
        // 色度列 j = x2/2 覆盖亮度 2j、2j+1；NV12 交错色度字节偏移为 2j = x2
        // （此处 x2 恒为偶）。
        const int u = uv_row[x2] - 128;
        const int v = uv_row[x2 + 1] - 128;
        row_out[ox * 3 + 0] = clamp8(yy + (454 * u) / 256);
        row_out[ox * 3 + 1] = clamp8(yy - (88 * u + 183 * v) / 256);
        row_out[ox * 3 + 2] = clamp8(yy + (359 * v) / 256);
      }
    }
    const std::size_t jpeg_size = tjBufSize(out_w, out_h, TJSAMP_420);
    if (ctx.jpeg.size() < jpeg_size) {
      ctx.jpeg.resize(jpeg_size);
    }
    jpeg_out = ctx.jpeg.data();
    out_size = ctx.jpeg.size();
    if (tjCompress2(ctx.handle, ctx.bgr.data(), static_cast<int>(out_w), 0,
                    static_cast<int>(out_h), TJPF_BGR, &jpeg_out, &out_size,
                    TJSAMP_420, jpeg_quality_, TJFLAG_FASTDCT) != 0) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "jpeg encode failed: %s", tjGetErrorStr());
      return;
    }
  } else {
    // Full-res fast path: turbojpeg consumes the YUV planes directly, skipping
    // the BGR conversion entirely — the 1088x2560 combined frame then encodes
    // in ~73 ms on the X5 A55, inside the 100 ms frame grid. NV12's interleaved
    // UV is split into separate U/V planes first. 全幅快路径：turbojpeg 直接
    // 吃 YUV 平面、完全跳过 BGR 转换——1088x2560 拼接帧在 X5 A55 上编码约
    // 73ms，落在 100ms 帧网格内。NV12 交错的 UV 先拆成独立 U/V 平面。
    const std::size_t cw = width / 2;
    const std::size_t ch = height / 2;
    if (ctx.u_plane.size() < cw * ch) {
      ctx.u_plane.resize(cw * ch);
      ctx.v_plane.resize(cw * ch);
    }
    const uint8_t * uv_src = nv12 + static_cast<std::size_t>(width) * height;
    uint8_t * u = ctx.u_plane.data();
    uint8_t * v = ctx.v_plane.data();
    for (std::size_t j = 0; j < ch; ++j) {
      const uint8_t * uv = uv_src + j * width;
      uint8_t * ur = u + j * cw;
      uint8_t * vr = v + j * cw;
      for (std::size_t i = 0; i < cw; ++i) {
        ur[i] = uv[2 * i];
        vr[i] = uv[2 * i + 1];
      }
    }
    const std::size_t jpeg_size = tjBufSize(width, height, TJSAMP_420);
    if (ctx.jpeg.size() < jpeg_size) {
      ctx.jpeg.resize(jpeg_size);
    }
    const unsigned char * planes[3] = {nv12, u, v};
    const int strides[3] = {static_cast<int>(width), static_cast<int>(cw),
                            static_cast<int>(cw)};
    jpeg_out = ctx.jpeg.data();
    out_size = ctx.jpeg.size();
    if (tjCompressFromYUVPlanes(ctx.handle, planes, static_cast<int>(width),
                                strides, static_cast<int>(height), TJSAMP_420,
                                &jpeg_out, &out_size, jpeg_quality_,
                                TJFLAG_FASTDCT) != 0) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "jpeg encode failed: %s", tjGetErrorStr());
      return;
    }
  }

  auto message = std::make_unique<sensor_msgs::msg::CompressedImage>();
  message->header.stamp = stamp;
  message->header.frame_id = stream.left_frame;
  message->format = "jpeg";
  message->data.assign(jpeg_out, jpeg_out + out_size);
  stream.compressed_publisher->publish(std::move(message));

  const double ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - time0).count();
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), kFpsLogIntervalSec * 1000,
    "%s compressed %ux%u q%d jpeg -> %lu KB in %.1f ms",
    stream_name(stream.type), out_w, out_h, jpeg_quality_,
    static_cast<unsigned long>(out_size / 1024), ms);
#endif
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
#ifdef DSC_HAVE_TURBOJPEG
  // Stop the JPEG worker before the streams (and the publishers they own) are
  // torn down: it must finish any in-flight encode and hand back its slot
  // swallow. 在释放流（及其发布器）之前先停掉 JPEG worker：让在途的编码结束、
  // 槽位回交，避免 worker 用到已释放的帧缓冲。
  {
    std::lock_guard<std::mutex> lock(jpeg_mutex_);
    jpeg_running_ = false;
  }
  jpeg_cv_.notify_all();
  for (auto & thread : jpeg_threads_) {
    if (thread.joinable()) {
      thread.join();
    }
  }
#endif
  for (auto & stream : streams_) {
    release_stream(stream);
  }

#ifdef DSC_HAVE_TURBOJPEG
  for (auto & ctx : jpeg_ctxs_) {
    if (ctx.handle != nullptr) {
      tjDestroy(ctx.handle);
      ctx.handle = nullptr;
    }
  }
#endif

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
