/**
 * @file rectify.hpp
 * @brief Binocular stereo rectification: max-frame map search + virtual calibration write-back.
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#ifndef DSC_BASE_RECTIFY_HPP
#define DSC_BASE_RECTIFY_HPP

#include <cstdint>
#include <vector>

#include "types.hpp"

namespace dsc {
namespace base {

/**
 * Binocular stereo rectification: automatically find the maximum Map + scale factor.
 *
 * Behavior:
 * - Output grid size:
 *     - Undistort using the source image size (e.g. 1088x1280);
 *     - Use the source size as the frame, align output grid centers to the undistorted
 *       optical center, and auto-search the maximum frame;
 *     - Pinhole model: output a maximum-frame grid Map at the source size (e.g. 1088x1280);
 *     - Fisheye model: once one side (e.g. width) is tangent to the undistorted
 *       butterfly-region boundary, grow the other side in 32-pixel steps until that side
 *       also touches the border (e.g. h); output the expanded maximum grid (e.g. 1088x1312).
 * - Distortion correction:
 *     - Automatically align the left/right images' fx, fy
 *     - After applying the rectification Map, image optical center = image center
 *     - Correct the post-rectification intrinsics/extrinsics and automatically write the
 *       virtual intrinsics/extrinsics back to *cal
 *
 * @param[in,out] cal      Calibration of the stereo pair, see the parameter notes below.
 * @param[in]     src_w    Width of one source image in pixels.
 * @param[in]     src_h    Height of one source image in pixels.
 * @param[out]    grid_w   Width of the rectified grid in pixels.
 * @param[out]    grid_h   Height of the rectified grid in pixels.
 * @param[out]    left_map Left remap table, overwritten; resized to grid_w * grid_h entries
 *                         in row-major order (row 0 = top row), each entry sampling the
 *                         source image as described by RemapPoint.
 * @param[out]    right_map Right remap table, filled like left_map.
 * @return Status::Ok on success, Status::ParamError when a pointer is null, the source
 *         image is smaller than 32x32 pixels, a focal length is not positive, or the two
 *         cameras use different distortion models.
 *
 * @note The caller owns every output: grid_w/grid_h are written but not read, the two map
 *       vectors are resized and filled, and their previous contents are discarded.
 * @note The calibration is modified in place and only on Status::Ok: the camera intrinsics
 *       of both cameras are replaced by the virtual (rectified) ones -- zero distortion,
 *       shared focal length, principal point at the grid center -- and the extrinsic
 *       rotations are multiplied by the rectification rotation, while the translations and
 *       the IMU intrinsics are left as they were.  Pass a copy if the original calibration
 *       is still needed.
 */
Status stereo_rectify(StereoImuModel *cal,
                      uint32_t src_w, uint32_t src_h,
                      uint32_t *grid_w, uint32_t *grid_h,
                      std::vector<RemapPoint> *left_map,
                      std::vector<RemapPoint> *right_map);

/**
 * Binocular stereo rectification to a fixed output size.
 *
 * Unlike stereo_rectify(), which searches for the maximum black-border-free grid (and
 * grows it past the source size for fisheye), this variant rectifies and scales straight
 * to a caller-chosen dst_w x dst_h grid. It is the entry point for a "terminal GDC": a
 * GDC that both undistorts and scales in one step, so no downstream PYM crop is needed.
 *
 * Behavior is otherwise identical to stereo_rectify() without the frame expansion:
 * - Fisheye: the fov_scale is searched for the requested dst size so the output is the
 *   largest black-border-free frame at that size.
 * - Pinhole: alpha=0 zoom+shift as usual.
 * - Both eyes share one focal length, the principal point is centered on dst, and the
 *   virtual intrinsics/extrinsics are written back to *cal at the dst resolution.
 *
 * @param[in,out] cal      Calibration of the stereo pair; intrinsics are replaced by the
 *                         virtual ones at the dst resolution on success.
 * @param[in]     src_w    Width of one source image in pixels.
 * @param[in]     src_h    Height of one source image in pixels.
 * @param[in]     dst_w    Width of the rectified output in pixels.
 * @param[in]     dst_h    Height of the rectified output in pixels.
 * @param[out]    left_map  Left remap table, resized to dst_w * dst_h entries, row-major.
 * @param[out]    right_map Right remap table, filled like left_map.
 * @return Status::Ok on success, Status::ParamError on a null pointer, a source smaller
 *         than 32x32 pixels, a zero dst dimension, a non-positive focal length, or
 *         differing distortion models between the two cameras.
 */
Status stereo_rectify_to(StereoImuModel *cal,
                         uint32_t src_w, uint32_t src_h,
                         uint32_t dst_w, uint32_t dst_h,
                         std::vector<RemapPoint> *left_map,
                         std::vector<RemapPoint> *right_map);

} // namespace base
} // namespace dsc

#endif // DSC_BASE_RECTIFY_HPP
