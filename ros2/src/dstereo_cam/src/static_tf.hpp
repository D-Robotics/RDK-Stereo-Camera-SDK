// Copyright (c) 2026 D-Robotics.
// SPDX-License-Identifier: MIT
#ifndef DSTEREO_CAM_STATIC_TF_HPP_
#define DSTEREO_CAM_STATIC_TF_HPP_

#include <cmath>
#include <vector>

#include "dstereo_cam.h"

namespace dstereo_cam::static_tf
{
inline constexpr char kRoot[] = "camera_link";
inline constexpr char kLeft[] = "camera_left_link";
inline constexpr char kRight[] = "camera_right_link";
inline constexpr char kRectLeft[] = "camera_rectify_left";
inline constexpr char kRectRight[] = "camera_rectify_right";
inline constexpr char kImu[] = "imu_link";

struct Transform {
  const char * parent;
  const char * child;
  double R[9];
  double T[3];
};

struct PoseView {
  const double * R;
  const double * T;
};

// Camera-only EEPROMs leave the IMU rotation all zero. Accept float roundoff,
// but not missing, non-finite or reflected poses.
// 纯相机标定的 IMU 旋转为全零。允许浮点舍入误差，不接受缺失、非有限或镜像的位姿。
inline bool valid_pose(PoseView pose)
{
  constexpr double orthogonality_tolerance = 1e-3;
  const double * r = pose.R;
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(pose.T[i])) {return false;}
    for (int j = i; j < 3; ++j) {
      const double dot = r[i] * r[j] + r[3 + i] * r[3 + j] + r[6 + i] * r[6 + j];
      if (!std::isfinite(dot) || std::abs(dot - (i == j ? 1.0 : 0.0)) > orthogonality_tolerance) {
        return false;
      }
    }
  }
  const double determinant = r[0] * (r[4] * r[8] - r[5] * r[7])
                         - r[1] * (r[3] * r[8] - r[5] * r[6])
                         + r[2] * (r[3] * r[7] - r[4] * r[6]);
  return determinant > 0.0;
}

inline std::vector<Transform> build(
  const dsc_calibration_t * physical, const dsc_calibration_t * rect,
  bool native_enabled, bool imu_present)
{
  // The root always denotes the physical left eye; only Native images need its named child.
  // 根始终代表物理左目；只有发布 Native 图像才需要它的具名子坐标系。
  std::vector<Transform> edges;
  if (native_enabled) {
    edges.push_back({kRoot, kLeft, {1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 0, 0}});
  }
  if (!physical) {return edges;}

  const auto add = [&](const char * parent, const char * child, PoseView p, PoseView c) {
    if (!valid_pose(p) || !valid_pose(c)) {return false;}
    // From two sensor-to-reference poses: R = Rpᵀ Rc, T = Rpᵀ (Tc - Tp).
    // 由两个传感器到参考系的位姿，求子坐标到父坐标的变换。
    Transform tf{parent, child, {}, {}};
    for (int i = 0; i < 3; ++i) {
      for (int k = 0; k < 3; ++k) {
        const double a = p.R[3 * k + i];
        tf.T[i] += a * (c.T[k] - p.T[k]);
        for (int j = 0; j < 3; ++j) {
          tf.R[3 * i + j] += a * c.R[3 * k + j];
        }
      }
      if (!std::isfinite(tf.T[i])) {return false;}
    }
    edges.push_back(tf);
    return true;
  };

  const PoseView left{physical->camera_left_R, physical->camera_left_T};
  if (native_enabled) {
    add(kLeft, kRight, left, {physical->camera_right_R, physical->camera_right_T});
  }
  if (rect) {
    const PoseView rect_left{rect->camera_left_R, rect->camera_left_T};
    if (add(kRoot, kRectLeft, left, rect_left)) {
      add(kRectLeft, kRectRight, rect_left, {rect->camera_right_R, rect->camera_right_T});
    }
  }
  if (imu_present) {add(kRoot, kImu, left, {physical->imu_R, physical->imu_T});}
  return edges;
}
}  // namespace dstereo_cam::static_tf

#endif  // DSTEREO_CAM_STATIC_TF_HPP_
