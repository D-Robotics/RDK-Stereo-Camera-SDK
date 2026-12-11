/**
 * @file dstereo_cam_node.cpp
 * @brief ROS 2 node for publishing RDK stereo images, calibration, IMU data, and TF.
 *
 * The node owns one SDK device handle, copies SDK-allocated frame buffers into
 * sensor_msgs messages, publishes camera calibration when an EEPROM is present,
 * and broadcasts the calibrated sensor transforms.
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <limits>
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

/** @return Size in bytes of a tightly packed NV12 frame. */
size_t nv12_bytes(const dsc_image_nv12_t & frame)
{
  return static_cast<size_t>(frame.width) * frame.height * 3 / 2;
}

/**
 * @brief Copy one SDK frame into a ROS image message.
 *
 * @param[in] frame Source frame; its pixel buffer remains owned by the caller.
 * @param[in] encoding ROS image-encoding string.
 * @param[in] bytes Number of source bytes to copy.
 * @param[in] frame_id Coordinate frame assigned to the message.
 * @param[in] stamp ROS timestamp assigned to the message.
 * @return A complete sensor_msgs/Image message owning its copied pixel data.
 */
std::unique_ptr<sensor_msgs::msg::Image> make_image(
  const dsc_image_nv12_t & frame, const char * encoding, size_t bytes,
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
  image->data.resize(bytes);
  std::memcpy(image->data.data(), frame.data, bytes);
  return image;
}

/** @brief Copy the NV12 luma plane into a mono8 ROS image. */
std::unique_ptr<sensor_msgs::msg::Image> make_gray(
  const dsc_image_nv12_t & frame, const std::string & frame_id, const rclcpp::Time & stamp)
{
  return make_image(
    frame, "mono8", static_cast<size_t>(frame.width) * frame.height, frame_id, stamp);
}

/** @brief Copy a complete tightly packed NV12 frame into a ROS image. */
std::unique_ptr<sensor_msgs::msg::Image> make_nv12(
  const dsc_image_nv12_t & frame, const std::string & frame_id, const rclcpp::Time & stamp)
{
  return make_image(frame, "nv12", nv12_bytes(frame), frame_id, stamp);
}

/**
 * @brief Convert a row-major 3x3 rotation matrix to a quaternion.
 * @param[in] R Proper rotation matrix in row-major order.
 * @return Quaternion representing the same rotation, computed with Shepperd's method.
 */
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

/** Convert a validated ROS parameter string to the SDK camera-mode enum. */
dsc_camera_mode_t camera_mode_of(const std::string & mode)
{
  if (mode == "raw") {
    return DSC_CAMERA_MODE_RAW;
  }
  if (mode == "resize") {
    return DSC_CAMERA_MODE_RESIZE;
  }
  if (mode == "rect") {
    return DSC_CAMERA_MODE_RECT;
  }
  throw std::invalid_argument("camera_mode must be raw, rect, or resize");
}

/** Convert a validated ROS parameter string to the SDK stereo-layout enum. */
dsc_stereo_layout_t stitch_of(const std::string & stitch)
{
  if (stitch == "none") {
    return DSC_STEREO_LAYOUT_NONE;
  }
  if (stitch == "left_right") {
    return DSC_STEREO_LAYOUT_LEFT_RIGHT;
  }
  if (stitch == "right_left") {
    return DSC_STEREO_LAYOUT_RIGHT_LEFT;
  }
  if (stitch == "top_bottom") {
    return DSC_STEREO_LAYOUT_TOP_BOTTOM;
  }
  if (stitch == "bottom_top") {
    return DSC_STEREO_LAYOUT_BOTTOM_TOP;
  }
  throw std::invalid_argument(
    "stitch must be none, left_right, right_left, top_bottom, or bottom_top");
}

/** out = A^T * B for row-major 3x3 rotations. */
void rot_transpose_mul(const double A[9], const double B[9], double out[9])
{
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      out[row * 3 + col] =
        A[row] * B[col] + A[3 + row] * B[3 + col] + A[6 + row] * B[6 + col];
    }
  }
}

/** out = A^T * v for a row-major 3x3 rotation. */
void rot_transpose_mul_vec(const double A[9], const double v[3], double out[3])
{
  for (int row = 0; row < 3; ++row) {
    out[row] = A[row] * v[0] + A[3 + row] * v[1] + A[6 + row] * v[2];
  }
}

/** Reduce a (possibly stitched) frame's full pixel size to one eye's region.
 * The SDK packs both eyes into one frame for the stitched layouts, so CameraInfo
 * width/height must name the single-eye extent that K/D describe. */
void eye_extent(uint32_t & width, uint32_t & height, dsc_stereo_layout_t layout)
{
  switch (layout) {
    case DSC_STEREO_LAYOUT_TOP_BOTTOM:
    case DSC_STEREO_LAYOUT_BOTTOM_TOP:
      height /= 2;
      break;
    case DSC_STEREO_LAYOUT_LEFT_RIGHT:
    case DSC_STEREO_LAYOUT_RIGHT_LEFT:
      width /= 2;
      break;
    default:
      break;
  }
}

}  // namespace

/**
 * @brief Owns one DSC device and publishes its camera and IMU streams.
 *
 * Construction declares and validates parameters, initializes the SDK, reads
 * calibration, creates publishers, and emits static transforms. start() begins
 * capture and installs the publishing timer. The destructor stops capture, frees
 * any pending SDK frame buffers, and destroys the device handle.
 *
 * This class adds no synchronization of its own. Stream state is consumed by the
 * single wall-timer callback created in start().
 */
class DstereoCamNode : public rclcpp::Node
{
public:
  DstereoCamNode();
  ~DstereoCamNode() override;

  /**
   * @brief Start SDK capture and create the publishing timer.
   *
   * dsc_start() launches the SDK worker threads and returns; when an IMU is
   * present, the camera worker waits for the FSYNC handshake in the background.
   */
  void start();

private:
  void declare_parameters();
  dsc_config_t build_config() const;
  void open_device();
  /**
   * @brief Read the EEPROM's physical (raw) extrinsics before the RECT pipeline rewrites them.
   *
   * RECT initialization replaces each camera pose with a virtual parallel-stereo pose in
   * place, and the SDK exposes no raw-extrinsic query afterwards. The native side stream
   * carries unrectified pixels, so its TF must come from the physical poses. This opens a
   * throwaway RAW device, reads the calibration, and destroys it; failure leaves
   * raw_calibrated_ false and the node falls back to the rectified extrinsics.
   */
  void read_raw_calibration_prepass();
  void load_calibration();
  void create_publishers();

  /** Fetch at most one pending item per stream and publish the older SDK timestamp. */
  void timer_callback();
  void publish_camera();
  void publish_native();
  void publish_imu();
  void publish_transforms();
  void release_frames();

  /** Build a CameraInfo at a given output geometry, scaling K by @p scale (1.0 keeps it).
   * @p frame_id and @p stereo_translation belong to the stream that produced the intrinsics,
   * so the rectified and native streams never share a pose. */
  sensor_msgs::msg::CameraInfo camera_info_for(
    const dsc_camera_intrinsics_t & intrinsics, bool left_eye, const rclcpp::Time & stamp,
    uint32_t width, uint32_t height, double scale, const std::string & frame_id,
    const double stereo_translation[3]) const;

  /**
   * @brief ROS time for a device timestamp.
   *
   * The camera frames and the IMU packets carry timestamps from the same device clock, whose
   * epoch is not the ROS clock's. The offset between the two clocks is measured from the first
   * item that carries a device timestamp and reused for both streams, so their relative timing
   * survives the conversion.
   *
   * @param[in] device_ns Device timestamp in nanoseconds; 0 means the item carries none.
   * @return The matching ROS time, or the current time when @p device_ns is 0.
   */
  rclcpp::Time device_stamp(uint64_t device_ns);

  // Validated ROS parameters and values derived from them.
  std::string device_model_;
  std::string camera_mode_;
  std::string stitch_;
  std::string image_topic_;
  std::string left_image_topic_;
  std::string right_image_topic_;
  std::string imu_topic_;
  // ISP tuning override. Empty keeps whatever the platform preset names; a value replaces
  // it, and the platform reads the literal "disable" as "load no tuning".
  std::string tuning_file_;
  std::string frame_id_;
  std::string right_frame_id_;
  std::string imu_frame_id_;
  // Frames of the rectified (virtual) stereo pair. They are children of the physical
  // camera frames and are used only when the raw/native split is active.
  std::string rect_frame_id_;
  std::string rect_right_frame_id_;
  uint32_t eye_width_ = 0;
  uint32_t eye_height_ = 0;
  uint32_t fps_ = 30;
  uint32_t odr_ = 200;
  int64_t timer_period_ms_ = 1;
  // Device clock to ROS clock offset in nanoseconds, filled by device_stamp().
  int64_t stamp_offset_ns_ = 0;
  bool stamp_offset_valid_ = false;
  bool gray_ = false;
  bool stitched_ = false;
  // Rectified depth stream (read point B) on the main topics + an original (read
  // point A) side stream for VIO on the _native topics. rect_enable_ pins the
  // camera mode to Rect; the main topics stay byte-for-byte what they are without
  // it, so depth consumers need no change. native_downscale_ box-downsamples the
  // original by that integer factor (e.g. 2 => sensor/2), and its CameraInfo K is
  // scaled to match so auto_gen-style calibration resolves to the stream geometry.
  bool rect_enable_ = false;
  uint32_t native_downscale_ = 1;
  // YNR (2D/3D noise reduction) master switch and per-block enables; the node is
  // inserted on the ISP online stream and fed into PYM/GDC. Off by default.
  // YNR（2D/3D 降噪）总开关与各模块开关；节点插在 ISP 在线流上，喂给 PYM/GDC。默认关。
  bool ynr_enable_ = false;
  bool ynr_2d_en_ = false;
  bool ynr_3d_en_ = false;

  // SDK device state and calibration cached after initialization.
  dsc_device_t * device_ = nullptr;
  bool imu_present_ = false;
  bool calibrated_ = false;
  dsc_camera_intrinsics_t intrinsics_left_ = {};
  dsc_camera_intrinsics_t intrinsics_right_ = {};
  // Native (sensor-geometry) intrinsics for the _native original stream.
  bool native_calibrated_ = false;
  dsc_camera_intrinsics_t native_intrinsics_left_ = {};
  dsc_camera_intrinsics_t native_intrinsics_right_ = {};
  double stereo_T_[3] = {0.0, 0.0, 0.0};         // Translation of the left-to-right transform; used by P[3].
  double right_R_[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  double right_T_[3] = {0.0, 0.0, 0.0};          // Right sensor pose expressed in the left-camera frame.
  double imu_R_[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  double imu_T_[3] = {0.0, 0.0, 0.0};            // IMU pose expressed in the left-camera frame.
  // Rectified left camera pose in the EEPROM reference frame, for the virtual-frame TF.
  double rect_left_R_[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  double rect_left_T_[3] = {0.0, 0.0, 0.0};

  // Physical (pre-RECT) calibration read by read_raw_calibration_prepass(). When
  // raw_calibrated_ is true the camera_link pair and imu_link use these physical poses,
  // and the rectified stream moves onto the rect_* frames.
  bool raw_extrinsics_prepass_ = true;
  bool raw_calibrated_ = false;
  double raw_left_R_[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};  // Absolute left pose.
  double raw_left_T_[3] = {0.0, 0.0, 0.0};
  double raw_right_in_left_R_[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  double raw_right_in_left_T_[3] = {0.0, 0.0, 0.0};  // TF camera_link -> camera_right_link.
  double raw_imu_R_[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  double raw_imu_T_[3] = {0.0, 0.0, 0.0};            // TF camera_link -> imu_link.
  double raw_stereo_T_[3] = {0.0, 0.0, 0.0};         // P[3] translation of the native stream.

  /** One caller-owned pending item per stream, retained until timestamp ordering selects it. */
  bool frame_ready_ = false;
  dsc_image_nv12_t frame_left_ = {};
  dsc_image_nv12_t frame_right_ = {};          // Remains empty for stitched output.
  // Pending original (read point A) frame pair; only used with rect_enable_.
  bool native_ready_ = false;
  dsc_image_nv12_t native_frame_left_ = {};
  dsc_image_nv12_t native_frame_right_ = {};
  bool packet_ready_ = false;
  dsc_imu_packet_t packet_ = {};

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_image_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr right_image_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr native_image_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr native_left_image_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr native_right_image_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr gray_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_gray_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr right_gray_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr right_info_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr native_left_info_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr native_right_info_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

DstereoCamNode::DstereoCamNode()
: rclcpp::Node("dsc")
{
  declare_parameters();
  open_device();
  load_calibration();
  create_publishers();
  publish_transforms();

  RCLCPP_INFO(
    get_logger(),
    "DSC ready: %s %s %s %ux%u fps=%u odr=%u stitch=%s gray=%s rect=%s native_scale=%u "
    "raw_extrinsics=%s imu=%s calibration=%s (sdk %s)",
    dsc_platform(), device_model_.c_str(), camera_mode_.c_str(),
    eye_width_, eye_height_, fps_, odr_, stitch_.c_str(), gray_ ? "on" : "off",
    rect_enable_ ? "on" : "off", native_downscale_,
    raw_calibrated_ ? "on" : (rect_enable_ ? "fallback" : "n/a"),
    imu_present_ ? "yes" : "no", calibrated_ ? "yes" : "no", dsc_version());
}

void DstereoCamNode::declare_parameters()
{
  device_model_ = declare_parameter<std::string>("device", "GS130WI");
  camera_mode_ = declare_parameter<std::string>("camera_mode", "rect");
  stitch_ = declare_parameter<std::string>("stitch", "none");

  // Empty leaves the platform preset's own choice in place; "disable" means load no tuning
  // at all, which is the literal the platform's camera stack treats as "no effect library".
  tuning_file_ = declare_parameter<std::string>("tuning_file", "");

  // Topic parameters default to the existing mipi_cam naming convention. CameraInfo
  // and grayscale topic names are derived from their corresponding image topic.
  image_topic_ = declare_parameter<std::string>("image_topic", "image_combine");
  left_image_topic_ = declare_parameter<std::string>("left_image_topic", "image_left");
  right_image_topic_ = declare_parameter<std::string>("right_image_topic", "image_right");
  imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu_data");

  const int64_t output_width = declare_parameter<int64_t>("output_width", 544);
  const int64_t output_height = declare_parameter<int64_t>("output_height", 448);
  const int64_t fps = declare_parameter<int64_t>("fps", 30);
  const int64_t odr = declare_parameter<int64_t>("odr", 200);
  timer_period_ms_ = declare_parameter<int64_t>("timer_period_ms", 1);
  gray_ = declare_parameter<bool>("publish_gray", false);
  rect_enable_ = declare_parameter<bool>("rect_enable", false);
  const int64_t native_downscale = declare_parameter<int64_t>("native_downscale", 1);
  ynr_enable_ = declare_parameter<bool>("ynr_enable", false);
  ynr_2d_en_ = declare_parameter<bool>("ynr_2d_en", false);
  ynr_3d_en_ = declare_parameter<bool>("ynr_3d_en", false);

  frame_id_ = declare_parameter<std::string>("frame_id", "camera_link");
  right_frame_id_ = declare_parameter<std::string>("right_frame_id", "camera_right_link");
  imu_frame_id_ = declare_parameter<std::string>("imu_frame_id", "imu_link");
  rect_frame_id_ = declare_parameter<std::string>("rect_frame_id", "camera_link_rect");
  rect_right_frame_id_ = declare_parameter<std::string>(
    "rect_right_frame_id", "camera_right_link_rect");
  raw_extrinsics_prepass_ = declare_parameter<bool>("raw_extrinsics_prepass", true);

  if (output_width <= 0 || output_width > std::numeric_limits<uint32_t>::max() ||
    output_height <= 0 || output_height > std::numeric_limits<uint32_t>::max() ||
    fps <= 0 || fps > std::numeric_limits<uint32_t>::max() ||
    odr <= 0 || odr > std::numeric_limits<uint32_t>::max())
  {
    throw std::invalid_argument("output_width, output_height, fps, and odr must be positive uint32 values");
  }
  if (timer_period_ms_ <= 0) {
    throw std::invalid_argument("timer_period_ms must be positive");
  }
  if (native_downscale != 1 && native_downscale != 2) {
    throw std::invalid_argument("native_downscale must be 1 or 2");
  }
  native_downscale_ = static_cast<uint32_t>(native_downscale);

  eye_width_ = static_cast<uint32_t>(output_width);
  eye_height_ = static_cast<uint32_t>(output_height);
  fps_ = static_cast<uint32_t>(fps);
  odr_ = static_cast<uint32_t>(odr);
  stitched_ = stitch_of(stitch_) != DSC_STEREO_LAYOUT_NONE;

  // The native + rect dual stream is a RECT pipeline feature: enabling it pins the
  // mode (and with it the output dimensions, which size the rect stream).
  if (rect_enable_ && camera_mode_ != "rect") {
    RCLCPP_WARN(
      get_logger(), "rect_enable forces camera_mode=rect (was '%s')", camera_mode_.c_str());
    camera_mode_ = "rect";
  }
}

dsc_config_t DstereoCamNode::build_config() const
{
  // Keep the GNU C preset macro in config.c; this translation unit remains C++17.
  dsc_config_t config = dstereo_cam_config_from_define(
    device_model_.c_str(), camera_mode_of(camera_mode_),
    eye_width_, eye_height_, fps_, odr_, stitch_of(stitch_));

  // The preset names the platform's default effect library. An empty parameter keeps it;
  // anything else replaces it, so "disable" (or any library name) can be chosen per launch.
  // tuning_file_ outlives the returned struct, which is borrowed until dsc_init returns.
  if (!tuning_file_.empty()) {
    config.camera_config.tuning_file = tuning_file_.c_str();
  }

  // Read point A (native) + read point B (rectified) dual stream. The native
  // stream's downscale is done by the platform's hardware scaler.
  config.camera_config.native_stream_enable = rect_enable_;
  config.camera_config.native_downscale = native_downscale_;
  config.camera_config.ynr_enable = ynr_enable_;
  config.camera_config.ynr_2d_en = ynr_2d_en_;
  config.camera_config.ynr_3d_en = ynr_3d_en_;
  return config;
}

void DstereoCamNode::read_raw_calibration_prepass()
{
  // Only the rect + native dual stream needs physical extrinsics: there the main
  // stream is a virtual pair while the side stream keeps the sensor geometry.
  if (!rect_enable_) {
    return;
  }
  if (!raw_extrinsics_prepass_) {
    RCLCPP_WARN(
      get_logger(), "raw_extrinsics_prepass disabled; the native stream will use the "
      "rectified extrinsics and the rect frames will not be published");
    return;
  }

  const dsc_config_t rect_config = build_config();
  const uint32_t sensor_width = rect_config.camera_config.sensor_width;
  const uint32_t sensor_height = rect_config.camera_config.sensor_height;
  dsc_config_t raw_config = dstereo_cam_config_from_define(
    device_model_.c_str(), DSC_CAMERA_MODE_RAW, sensor_width, sensor_height,
    fps_, odr_, DSC_STEREO_LAYOUT_NONE);
  raw_config.camera_config.native_stream_enable = false;
  raw_config.camera_config.native_downscale = 1;
  if (!tuning_file_.empty()) {
    raw_config.camera_config.tuning_file = tuning_file_.c_str();
  }

  dsc_device_t * raw_device = dsc_create();
  if (raw_device == nullptr) {
    RCLCPP_ERROR(
      get_logger(), "raw calibration prepass: dsc_create failed; the native stream will "
      "use the rectified extrinsics");
    return;
  }
  const dsc_err_t init_error = dsc_init(raw_device, &raw_config);
  if (init_error != DSC_OK) {
    RCLCPP_ERROR(
      get_logger(), "raw calibration prepass: dsc_init failed (rc=%d); the native stream "
      "will use the rectified extrinsics", static_cast<int>(init_error));
    dsc_destroy(raw_device);
    return;
  }

  const char * imu_name = dsc_get_imu_name(raw_device);
  const bool has_imu = imu_name != nullptr && imu_name[0] != '\0';

  dsc_calibration_t raw_cal = {};
  bool ok = dsc_get_calibration(raw_device, &raw_cal) == DSC_OK;
  ok = ok && dsc_get_relative_R(
    raw_device, DSC_REF_CAMERA_RIGHT, DSC_REF_CAMERA_LEFT, raw_right_in_left_R_) == DSC_OK;
  ok = ok && dsc_get_relative_T(
    raw_device, DSC_REF_CAMERA_RIGHT, DSC_REF_CAMERA_LEFT, raw_right_in_left_T_) == DSC_OK;
  ok = ok && dsc_get_relative_T(
    raw_device, DSC_REF_CAMERA_LEFT, DSC_REF_CAMERA_RIGHT, raw_stereo_T_) == DSC_OK;
  if (has_imu) {
    ok = ok && dsc_get_relative_R(
      raw_device, DSC_REF_IMU, DSC_REF_CAMERA_LEFT, raw_imu_R_) == DSC_OK;
    ok = ok && dsc_get_relative_T(
      raw_device, DSC_REF_IMU, DSC_REF_CAMERA_LEFT, raw_imu_T_) == DSC_OK;
  }
  if (ok) {
    std::memcpy(raw_left_R_, raw_cal.camera_left_R, sizeof(raw_left_R_));
    std::memcpy(raw_left_T_, raw_cal.camera_left_T, sizeof(raw_left_T_));
  }
  dsc_destroy(raw_device);

  raw_calibrated_ = ok;
  if (ok) {
    RCLCPP_INFO(
      get_logger(),
      "raw calibration prepass: left_T=(%.9f, %.9f, %.9f) stereo_T=(%.9f, %.9f, %.9f) imu=%s",
      raw_left_T_[0], raw_left_T_[1], raw_left_T_[2],
      raw_stereo_T_[0], raw_stereo_T_[1], raw_stereo_T_[2], has_imu ? "yes" : "no");
  } else {
    RCLCPP_ERROR(
      get_logger(), "raw calibration prepass failed; the native stream will use the "
      "rectified extrinsics and the rect frames will not be published");
  }
}

void DstereoCamNode::open_device()
{
  read_raw_calibration_prepass();

  const dsc_config_t config = build_config();

  device_ = dsc_create();
  if (device_ == nullptr) {
    throw std::runtime_error("dsc_create failed");
  }

  const dsc_err_t error = dsc_init(device_, &config);
  if (error != DSC_OK) {
    dsc_destroy(device_);
    device_ = nullptr;
    throw std::runtime_error(
      "dsc_init failed: " + std::to_string(static_cast<int>(error)));
  }

  // The IMU is optional in every mode. A calibration EEPROM may be absent only
  // when RAW initialization succeeded; RESIZE and RECT require calibration.
  const char * imu_name = dsc_get_imu_name(device_);
  imu_present_ = imu_name != nullptr && imu_name[0] != '\0';
  const char * eeprom_name = dsc_get_eeprom_name(device_);
  calibrated_ = eeprom_name != nullptr && eeprom_name[0] != '\0';
}

void DstereoCamNode::load_calibration()
{
  // Keep identity/zero defaults when RAW mode initialized without an EEPROM.
  if (!calibrated_) {
    return;
  }

  dsc_get_camera_intrinsics(device_, DSC_CAMERA_LEFT_IDX, &intrinsics_left_);
  dsc_get_camera_intrinsics(device_, DSC_CAMERA_RIGHT_IDX, &intrinsics_right_);
  // The original (native) stream carries its own sensor-geometry intrinsics; they
  // are what auto_gen-style consumers (VIO) need to derive the stream's calibration.
  if (rect_enable_) {
    native_calibrated_ =
      dsc_get_native_camera_intrinsics(device_, DSC_CAMERA_LEFT_IDX, &native_intrinsics_left_) == DSC_OK &&
      dsc_get_native_camera_intrinsics(device_, DSC_CAMERA_RIGHT_IDX, &native_intrinsics_right_) == DSC_OK;
    if (!native_calibrated_) {
      RCLCPP_ERROR(
        get_logger(), "native stream enabled but dsc_get_native_camera_intrinsics failed; "
        "the _native topics will carry no CameraInfo");
    }
  }
  dsc_get_relative_T(device_, DSC_REF_CAMERA_LEFT, DSC_REF_CAMERA_RIGHT, stereo_T_);
  dsc_get_relative_R(device_, DSC_REF_CAMERA_RIGHT, DSC_REF_CAMERA_LEFT, right_R_);
  dsc_get_relative_T(device_, DSC_REF_CAMERA_RIGHT, DSC_REF_CAMERA_LEFT, right_T_);

  if (imu_present_) {
    dsc_get_relative_R(device_, DSC_REF_IMU, DSC_REF_CAMERA_LEFT, imu_R_);
    dsc_get_relative_T(device_, DSC_REF_IMU, DSC_REF_CAMERA_LEFT, imu_T_);
  }

  if (rect_enable_) {
    // Absolute pose of the virtual rectified left camera, used to chain the rect_
    // frames under the physical camera_link frame.
    dsc_calibration_t rect_cal = {};
    if (dsc_get_calibration(device_, &rect_cal) == DSC_OK) {
      std::memcpy(rect_left_R_, rect_cal.camera_left_R, sizeof(rect_left_R_));
      std::memcpy(rect_left_T_, rect_cal.camera_left_T, sizeof(rect_left_T_));
    }
    if (!raw_calibrated_) {
      RCLCPP_WARN(
        get_logger(), "raw extrinsics unavailable; rect and native streams share the "
        "rectified calibration");
    }
  }
}

void DstereoCamNode::create_publishers()
{
  const rclcpp::QoS image_qos = rclcpp::QoS(rclcpp::KeepLast(kImageQosDepth));

  if (stitched_) {
    image_publisher_ = create_publisher<sensor_msgs::msg::Image>(image_topic_, image_qos);
    if (gray_) {
      gray_publisher_ = create_publisher<sensor_msgs::msg::Image>(image_topic_ + "/gray", image_qos);
    }
  } else {
    left_image_publisher_ = create_publisher<sensor_msgs::msg::Image>(left_image_topic_, image_qos);
    right_image_publisher_ = create_publisher<sensor_msgs::msg::Image>(right_image_topic_, image_qos);
    if (gray_) {
      left_gray_publisher_ =
        create_publisher<sensor_msgs::msg::Image>(left_image_topic_ + "/gray", image_qos);
      right_gray_publisher_ =
        create_publisher<sensor_msgs::msg::Image>(right_image_topic_ + "/gray", image_qos);
    }
  }

  // Original side stream (read point A): the rectified stream stays on the main
  // topics, so existing depth consumers keep working untouched; VIO reads this
  // original-resolution copy under <topic>_native.
  if (rect_enable_) {
    if (stitched_) {
      native_image_publisher_ =
        create_publisher<sensor_msgs::msg::Image>(image_topic_ + "_native", image_qos);
    } else {
      native_left_image_publisher_ =
        create_publisher<sensor_msgs::msg::Image>(left_image_topic_ + "_native", image_qos);
      native_right_image_publisher_ =
        create_publisher<sensor_msgs::msg::Image>(right_image_topic_ + "_native", image_qos);
    }
  }

  // CameraInfo and sensor-frame transforms are published only when calibration exists.
  // The main topics carry the rectified stream and its rect intrinsics; the _native
  // side stream carries the original (sensor-geometry) intrinsics on its own topics.
  if (calibrated_) {
    const std::string left_info_topic = stitched_
      ? image_topic_ + "/left/camera_info" : left_image_topic_ + "/camera_info";
    const std::string right_info_topic = stitched_
      ? image_topic_ + "/right/camera_info" : right_image_topic_ + "/camera_info";
    left_info_publisher_ =
      create_publisher<sensor_msgs::msg::CameraInfo>(left_info_topic, image_qos);
    right_info_publisher_ =
      create_publisher<sensor_msgs::msg::CameraInfo>(right_info_topic, image_qos);

    if (rect_enable_ && native_calibrated_) {
      const std::string native_left_info_topic = stitched_
        ? image_topic_ + "_native/left/camera_info" : left_image_topic_ + "_native/camera_info";
      const std::string native_right_info_topic = stitched_
        ? image_topic_ + "_native/right/camera_info" : right_image_topic_ + "_native/camera_info";
      native_left_info_publisher_ =
        create_publisher<sensor_msgs::msg::CameraInfo>(native_left_info_topic, image_qos);
      native_right_info_publisher_ =
        create_publisher<sensor_msgs::msg::CameraInfo>(native_right_info_topic, image_qos);
    }
  }

  if (imu_present_) {
    imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::QoS(rclcpp::KeepLast(kImuQosDepth)));
  }
}

void DstereoCamNode::publish_transforms()
{
  if (!calibrated_) {
    return;
  }

  if (tf_broadcaster_ == nullptr) {
    tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
  }

  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  const rclcpp::Time stamp = now();
  auto push_transform = [&](
    const std::string & parent, const std::string & child, const double R[9], const double T[3]) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = stamp;
      tf.header.frame_id = parent;
      tf.child_frame_id = child;
      tf.transform.translation.x = T[0];
      tf.transform.translation.y = T[1];
      tf.transform.translation.z = T[2];
      tf.transform.rotation = quaternion_from_R(R);
      transforms.push_back(tf);
    };

  // camera_link is the physical left camera. Its pair and the IMU use the pre-RECT
  // poses when the raw prepass succeeded; otherwise keep the historical behavior.
  if (raw_calibrated_) {
    push_transform(frame_id_, right_frame_id_, raw_right_in_left_R_, raw_right_in_left_T_);
  } else {
    push_transform(frame_id_, right_frame_id_, right_R_, right_T_);
  }

  // Do not advertise an IMU child frame when no IMU was detected.
  if (imu_present_) {
    if (raw_calibrated_) {
      push_transform(frame_id_, imu_frame_id_, raw_imu_R_, raw_imu_T_);
    } else {
      push_transform(frame_id_, imu_frame_id_, imu_R_, imu_T_);
    }
  }

  if (raw_calibrated_) {
    // Physical left camera -> virtual rectified left camera: p_raw = R * p_rect + t,
    // with R = R_raw^T * R_rect and t = R_raw^T * (T_rect - T_raw). Rectification keeps
    // the optical center, so t only absorbs any reference-frame drift.
    double rect_in_raw_R[9];
    double rect_in_raw_T[3];
    double delta_T[3] = {
      rect_left_T_[0] - raw_left_T_[0],
      rect_left_T_[1] - raw_left_T_[1],
      rect_left_T_[2] - raw_left_T_[2]};
    rot_transpose_mul(raw_left_R_, rect_left_R_, rect_in_raw_R);
    rot_transpose_mul_vec(raw_left_R_, delta_T, rect_in_raw_T);
    const double translation_norm = std::sqrt(
      rect_in_raw_T[0] * rect_in_raw_T[0] + rect_in_raw_T[1] * rect_in_raw_T[1] +
      rect_in_raw_T[2] * rect_in_raw_T[2]);
    if (translation_norm > 1e-6) {
      RCLCPP_WARN(
        get_logger(), "rect virtual camera is %.9f m from the physical optical center; "
        "check the rect pipeline", translation_norm);
    }
    push_transform(frame_id_, rect_frame_id_, rect_in_raw_R, rect_in_raw_T);
    push_transform(rect_frame_id_, rect_right_frame_id_, right_R_, right_T_);
  }

  tf_broadcaster_->sendTransform(transforms);
}

sensor_msgs::msg::CameraInfo DstereoCamNode::camera_info_for(
  const dsc_camera_intrinsics_t & intrinsics, bool left_eye, const rclcpp::Time & stamp,
  uint32_t width, uint32_t height, double scale, const std::string & frame_id,
  const double stereo_translation[3]) const
{
  sensor_msgs::msg::CameraInfo info;
  info.header.stamp = stamp;
  info.header.frame_id = frame_id;
  info.width = width;
  info.height = height;
  info.distortion_model =
    intrinsics.dist_model == DSC_DIST_FISHEYE ? "equidistant" : "plumb_bob";

  // Scale the principal point about pixel centers so a box-downsampled stream keeps
  // its calibrated ray geometry.
  const double fx = intrinsics.fx * scale;
  const double fy = intrinsics.fy * scale;
  const double cx = (intrinsics.cx + 0.5) * scale - 0.5;
  const double cy = (intrinsics.cy + 0.5) * scale - 0.5;

  info.k = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};
  // CameraInfo::d is a variable-length vector; copy all eight SDK coefficients.
  // Distortion coefficients are dimensionless and independent of output scale.
  info.d.assign(intrinsics.dist_coeffs, intrinsics.dist_coeffs + 8);

  // No additional ROS-side rectification rotation is applied. P carries the
  // translation of the stream that produced these intrinsics; K and D retain the
  // SDK mode's intrinsics.
  info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  const double baseline_x = left_eye ? 0.0 : fx * stereo_translation[0] + cx * stereo_translation[2];
  info.p = {
    fx, 0.0, cx, baseline_x,
    0.0, fy, cy, 0.0,
    0.0, 0.0, 1.0, 0.0};
  return info;
}

void DstereoCamNode::release_frames()
{
  // SDK frame getters transfer malloc()-allocated buffers to the caller.
  free(frame_left_.data);
  free(frame_right_.data);
  frame_left_ = dsc_image_nv12_t{};
  frame_right_ = dsc_image_nv12_t{};
  free(native_frame_left_.data);
  free(native_frame_right_.data);
  native_frame_left_ = dsc_image_nv12_t{};
  native_frame_right_ = dsc_image_nv12_t{};
}

void DstereoCamNode::publish_camera()
{
  // Stamp from the device timestamp. Publication time follows the timer that drains the
  // stream and would carry no relation to when the frame was captured.
  const rclcpp::Time stamp = device_stamp(frame_left_.timestamp_ns);

  // Main topics carry the configured (rectified) stream and its intrinsics, with or
  // without the native side stream. When the raw/native split is active the rectified
  // stream lives on its own virtual frames so its pose never leaks onto the physical
  // camera frames that the native stream and the IMU transform use.
  const bool split = rect_enable_ && raw_calibrated_;
  const std::string & left_frame = split ? rect_frame_id_ : frame_id_;
  const std::string & right_frame = split ? rect_right_frame_id_ : right_frame_id_;
  const dsc_stereo_layout_t layout = stitch_of(stitch_);
  if (calibrated_) {
    uint32_t left_w = frame_left_.width, left_h = frame_left_.height;
    eye_extent(left_w, left_h, layout);
    uint32_t right_w = left_w, right_h = left_h;
    if (!stitched_) {
      right_w = frame_right_.width;
      right_h = frame_right_.height;
      eye_extent(right_w, right_h, layout);
    }
    left_info_publisher_->publish(
      camera_info_for(intrinsics_left_, true, stamp, left_w, left_h, 1.0, left_frame, stereo_T_));
    right_info_publisher_->publish(
      camera_info_for(intrinsics_right_, false, stamp, right_w, right_h, 1.0, right_frame, stereo_T_));
  }

  if (stitched_) {
    image_publisher_->publish(make_nv12(frame_left_, left_frame, stamp));
    if (gray_) {
      gray_publisher_->publish(make_gray(frame_left_, left_frame, stamp));
    }
  } else {
    left_image_publisher_->publish(make_nv12(frame_left_, left_frame, stamp));
    right_image_publisher_->publish(make_nv12(frame_right_, right_frame, stamp));
    if (gray_) {
      left_gray_publisher_->publish(make_gray(frame_left_, left_frame, stamp));
      right_gray_publisher_->publish(make_gray(frame_right_, right_frame, stamp));
    }
  }

  release_frames();
}

void DstereoCamNode::publish_native()
{
  // Read point A: the original (unrectified) frames for VIO. The hardware scaler
  // already applied native_downscale_, and the SDK hands out intrinsics at the same
  // geometry, so publish both the frame and its CameraInfo as-is.
  const rclcpp::Time stamp = device_stamp(native_frame_left_.timestamp_ns);

  if (native_left_info_publisher_ && native_right_info_publisher_) {
    // Same single-eye extent derivation as the main stream: the hardware scaler
    // already fits the native intrinsics to this geometry, and the stitching layout
    // decides whether the packed frame is halved on the height or the width.
    const dsc_stereo_layout_t layout = stitch_of(stitch_);
    uint32_t left_w = native_frame_left_.width, left_h = native_frame_left_.height;
    eye_extent(left_w, left_h, layout);
    uint32_t right_w = left_w, right_h = left_h;
    if (!stitched_) {
      right_w = native_frame_right_.width;
      right_h = native_frame_right_.height;
      eye_extent(right_w, right_h, layout);
    }
    // The native stream keeps the physical sensor geometry: raw intrinsics, raw
    // baseline in P[3], and the physical camera frames.
    const double * native_stereo_T = raw_calibrated_ ? raw_stereo_T_ : stereo_T_;
    native_left_info_publisher_->publish(
      camera_info_for(native_intrinsics_left_, true, stamp, left_w, left_h, 1.0, frame_id_, native_stereo_T));
    native_right_info_publisher_->publish(
      camera_info_for(native_intrinsics_right_, false, stamp, right_w, right_h, 1.0, right_frame_id_, native_stereo_T));
  }

  if (stitched_) {
    native_image_publisher_->publish(make_nv12(native_frame_left_, frame_id_, stamp));
  } else {
    native_left_image_publisher_->publish(
      make_nv12(native_frame_left_, frame_id_, stamp));
    native_right_image_publisher_->publish(
      make_nv12(native_frame_right_, right_frame_id_, stamp));
  }

  free(native_frame_left_.data);
  free(native_frame_right_.data);
  native_frame_left_ = dsc_image_nv12_t{};
  native_frame_right_ = dsc_image_nv12_t{};
}

rclcpp::Time DstereoCamNode::device_stamp(uint64_t device_ns)
{
  if (device_ns == 0) {
    return now();
  }
  if (!stamp_offset_valid_) {
    stamp_offset_ns_ = now().nanoseconds() - static_cast<int64_t>(device_ns);
    stamp_offset_valid_ = true;
  }
  return rclcpp::Time(static_cast<int64_t>(device_ns) + stamp_offset_ns_);
}

void DstereoCamNode::publish_imu()
{
  sensor_msgs::msg::Imu message;
  // Stamp from the device timestamp, on the same clock as the camera messages.
  message.header.stamp = device_stamp(packet_.timestamp_ns);
  message.header.frame_id = imu_frame_id_;

  // The device reports no orientation: identity plus the first covariance element
  // set to -1 is how sensor_msgs/Imu says "no estimate here".
  message.orientation.w = 1.0;
  message.orientation_covariance[0] = -1.0;

  message.angular_velocity.x = packet_.gyro[0];
  message.angular_velocity.y = packet_.gyro[1];
  message.angular_velocity.z = packet_.gyro[2];

  message.linear_acceleration.x = packet_.accel[0];
  message.linear_acceleration.y = packet_.accel[1];
  message.linear_acceleration.z = packet_.accel[2];

  // All-zero covariance is how sensor_msgs/Imu says "covariance unknown".
  imu_publisher_->publish(message);
}

void DstereoCamNode::timer_callback()
{
  // One message per call, rather than one per message that happens to be ready.
  // The SDK hands over a frame's worth of IMU samples in a single batch, and
  // publishing the whole batch back to back makes a subscriber with a shallow
  // queue drop its tail.  At one message per period the timer is still fast
  // enough to carry both streams.
  if (!frame_ready_ && dsc_available_camera(device_) > 0) {
    // Main topics always carry the configured output (rectified in Rect mode).
    const dsc_err_t error = stitched_ ?
      dsc_get_stereo_nv12_frame(device_, &frame_left_) :
      dsc_get_nv12_frame(device_, &frame_left_, &frame_right_);
    frame_ready_ = error == DSC_OK;
  }

  // The original side stream (read point A) is not gated on the IMU ordering:
  // it publishes as soon as a native frame is ready, stamped by its own device clock.
  if (rect_enable_ && !native_ready_ && dsc_available_native_camera(device_) > 0) {
    const dsc_err_t error = stitched_ ?
      dsc_get_stereo_native_nv12_frame(device_, &native_frame_left_) :
      dsc_get_native_nv12_frame(device_, &native_frame_left_, &native_frame_right_);
    native_ready_ = error == DSC_OK;
  }

  if (!packet_ready_ && imu_present_ && dsc_available_imu(device_) > 0) {
    packet_ready_ = dsc_get_imu_packet(device_, &packet_) == DSC_OK;
  }

  if (rect_enable_ && native_ready_) {
    publish_native();
    native_ready_ = false;
  }

  if (!frame_ready_) {
    return;
  }
  if (imu_present_ && !packet_ready_) {
    return;  // hold the frame until there is an IMU sample to compare against
  }

  // Hold one sample per stream and publish the older one, so image and IMU leave
  // in timestamp order and neither overtakes the other.
  if (!imu_present_ || frame_left_.timestamp_ns <= packet_.timestamp_ns) {
    publish_camera();
    frame_ready_ = false;
  } else {
    publish_imu();
    packet_ready_ = false;
  }
}

void DstereoCamNode::start()
{
  const dsc_err_t error = dsc_start(device_);
  if (error != DSC_OK) {
    throw std::runtime_error(
      "dsc_start failed: " + std::to_string(static_cast<int>(error)));
  }

  timer_ = create_wall_timer(
    std::chrono::milliseconds(timer_period_ms_), [this]() {timer_callback();});
}

DstereoCamNode::~DstereoCamNode()
{
  if (timer_) {
    timer_->cancel();
  }
  release_frames();

  if (device_ != nullptr) {
    // deinit() stops the threads itself, but stopping explicitly means none can
    // still be running should it fail before it gets that far.
    dsc_stop(device_);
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
