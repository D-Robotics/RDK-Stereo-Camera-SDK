// Copyright (c) 2026 D-Robotics.
// SPDX-License-Identifier: MIT
#include "static_tf.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace tf = dstereo_cam::static_tf;
using Tree = std::vector<tf::Transform>;

static void require(bool result, const char * message)
{
  if (!result) {throw std::runtime_error(message);}
}

static const tf::Transform * find(const Tree & tree, std::string_view child)
{
  const tf::Transform * found = nullptr;
  for (const auto & edge : tree) {
    if (child == edge.child) {
      require(found == nullptr, "a child has two parents");
      found = &edge;
    }
  }
  return found;
}

static void expect(const Tree & tree, std::string_view parent, std::string_view child,
  const double (&rotation)[9], const double (&offset)[3])
{
  const auto * e = find(tree, child);
  require(e && parent == e->parent, "wrong parent or missing frame");
  for (int i = 0; i < 9; ++i) {require(std::abs(e->R[i] - rotation[i]) < 1e-10, "wrong rotation");}
  for (int i = 0; i < 3; ++i) {require(std::abs(e->T[i] - offset[i]) < 1e-10, "wrong translation");}
}

int main()
{
  try {
    const double id[9] = {1,0,0, 0,1,0, 0,0,1};
    const double z90[9] = {0,-1,0, 1,0,0, 0,0,1};
    const double zminus90[9] = {0,1,0, -1,0,0, 0,0,1};
    const double x90[9] = {1,0,0, 0,0,-1, 0,1,0};
    const double origin[3] = {0,0,0};
    const double ref_left[3] = {1,2,3};
    const double ref_right[3] = {1,2.07,3};
    const double ref_imu[3] = {1.02,2.03,3.04};
    const double imu_rotation[9] = {0,0,1, 1,0,0, 0,1,0};  // z90 * x90
    dsc_calibration_t phys{}, rect{};
    std::copy_n(z90, 9, phys.camera_left_R); std::copy_n(ref_left, 3, phys.camera_left_T);
    std::copy_n(id, 9, phys.camera_right_R); std::copy_n(ref_right, 3, phys.camera_right_T);
    std::copy_n(imu_rotation, 9, phys.imu_R); std::copy_n(ref_imu, 3, phys.imu_T);
    std::copy_n(id, 9, rect.camera_left_R); std::copy_n(ref_left, 3, rect.camera_left_T);
    std::copy_n(id, 9, rect.camera_right_R); std::copy_n(ref_right, 3, rect.camera_right_T);

    const auto full = tf::build(&phys, &rect, true, true);
    const double baseline[3] = {0.07,0,0}, rect_baseline[3] = {0,0.07,0};
    const double imu_offset[3] = {0.03,-0.02,0.04};
    require(full.size() == 5, "expected all five edges");
    expect(full, "camera_link", "camera_left_link", id, origin);
    expect(full, "camera_left_link", "camera_right_link", zminus90, baseline);
    expect(full, "camera_link", "camera_rectify_left", zminus90, origin);
    expect(full, "camera_rectify_left", "camera_rectify_right", id, rect_baseline);
    expect(full, "camera_link", "imu_link", x90, imu_offset);

    auto t = tf::build(&phys, nullptr, true, true);
    require(t.size() == 3 && !find(t, "camera_rectify_left") && !find(t, "camera_rectify_right"),
      "native-only emitted rect TF");
    t = tf::build(&phys, &rect, false, true);
    require(t.size() == 3 && !find(t, "camera_left_link") && !find(t, "camera_right_link"),
      "rectify-only emitted native TF");
    expect(t, "camera_link", "camera_rectify_left", zminus90, origin);
    expect(t, "camera_rectify_left", "camera_rectify_right", id, rect_baseline);
    expect(t, "camera_link", "imu_link", x90, imu_offset);
    t = tf::build(&phys, &rect, false, false);
    require(t.size() == 2 && !find(t, "imu_link"), "missing hardware emitted IMU TF");
    dsc_calibration_t bad = phys;
    std::fill_n(bad.imu_R, 9, 0.0);
    t = tf::build(&bad, &rect, true, true);
    require(t.size() == 4 && !find(t, "imu_link"), "zeroed EEPROM IMU pose emitted TF");
    bad = phys; bad.imu_T[0] = std::numeric_limits<double>::infinity();
    require(!find(tf::build(&bad, &rect, true, true), "imu_link"), "infinite translation accepted");
    bad = rect; bad.camera_left_R[0] = -1;  // reflection rather than rotation
    t = tf::build(&phys, &bad, true, true);
    require(t.size() == 3 && !find(t, "camera_rectify_right"), "orphan rect branch");
    bad = rect; bad.camera_right_R[5] = std::numeric_limits<double>::quiet_NaN();
    t = tf::build(&phys, &bad, true, true);
    require(t.size() == 4 && find(t, "camera_rectify_left") && !find(t, "camera_rectify_right"),
      "bad right pose affected other edges");
    t = tf::build(nullptr, &rect, true, true);
    require(t.size() == 1, "fabricated physical pose");
    expect(t, "camera_link", "camera_left_link", id, origin);
    require(tf::build(nullptr, &rect, false, true).empty(), "rect-only fabricated a native identity");
  } catch (const std::exception & err) {
    std::fprintf(stderr, "%s\n", err.what());
    return 1;
  }
  return 0;
}
