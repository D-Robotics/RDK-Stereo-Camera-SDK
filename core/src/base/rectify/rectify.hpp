/**
 * @file rectify.hpp
 * @brief Generate sampling grids for GDC without configuring hardware.
 * @brief 生成 GDC 采样网格，不配置硬件。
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

/* Both generators produce dst_w * dst_h samples in row-major order. Each sample
 * points into the actual GDC input, before its half-pixel offset and upper clamp.
 * The input dimensions describe that image after any VSE/PYM resizing and before
 * the install rotation. Use cal->install_angle (clockwise,
 * in degrees: 0, 90, 180 or 270). Use a separate calibration copy per stream.
 * 两个函数均生成 dst_w * dst_h 个行主序采样点。点坐标对应 GDC 实际输入，不含半像素补偿和上界钳位。
 * 输入尺寸对应 GDC 实际输入，即 VSE/PYM 缩放之后、安装旋转之前。
 * 安装角取自 cal->install_angle，单位为度，顺时针 0、90、180 或 270。每路使用独立标定副本。
 */

/**
 * @brief Generate stereo rectification grids at the requested output size.
 * @brief 生成指定输出尺寸的双目矫正网格。
 *
 * Combines install rotation and stereo rectification in one grid per eye.
 * Input calibration uses the installed orientation, with intrinsics scaled for
 * the GDC input dimensions expressed in that orientation. On success, cal
 * receives the virtual intrinsics and extrinsics for the requested output size.
 * 每目用一张网格完成安装旋转和双目矫正。输入标定使用安装朝向，内参须换算到该朝向下的
 * GDC 输入尺寸。成功时，cal 回写目标尺寸对应的虚拟内外参。
 *
 * @param[in,out] cal Input stereo intrinsics and extrinsics; updated on success. 输入双目内外参，成功时回写。
 * @param[in] src_w GDC input width per eye. GDC 单目输入宽度。
 * @param[in] src_h GDC input height per eye. GDC 单目输入高度。
 * @param[in] dst_w Output width per eye. 单目输出宽度。
 * @param[in] dst_h Output height per eye. 单目输出高度。
 * @param[out] left_map Left-eye grid. 左目网格。
 * @param[out] right_map Right-eye grid. 右目网格。
 */
Status stereo_rectify(StereoImuModel *cal,
                      uint32_t src_w, uint32_t src_h,
                      uint32_t dst_w, uint32_t dst_h,
                      std::vector<RemapPoint> *left_map,
                      std::vector<RemapPoint> *right_map);

/**
 * @brief Generate a shared grid for the unrectified stereo stream.
 * @brief 为未矫正的双目流生成左右目共用的网格。
 *
 * Applies install rotation and aspect-preserving resize, cropping the input
 * symmetrically when its aspect ratio differs. It does not apply stereo
 * rectification or distortion correction. If cal is provided, use its install
 * angle and update it to match the output on success. With NULL, use zero rotation.
 * 按安装角旋转并等比缩放，宽高比不同时从中间对称裁剪。不做双目矫正或去畸变。
 * 传入 cal 时使用其中的安装角，成功后回写出图标定；传 NULL 时不旋转。
 *
 * @param[in,out] cal Optional input calibration, updated on success. 可选输入标定，成功时回写。
 * @param[in] src_w GDC input width per eye. GDC 单目输入宽度。
 * @param[in] src_h GDC input height per eye. GDC 单目输入高度。
 * @param[in] dst_w Output width per eye. 单目输出宽度。
 * @param[in] dst_h Output height per eye. 单目输出高度。
 * @param[out] left_map Left-eye grid. 左目网格。
 * @param[out] right_map Right-eye grid. 右目网格。
 */
Status stereo_resize(StereoImuModel *cal,
                     uint32_t src_w, uint32_t src_h,
                     uint32_t dst_w, uint32_t dst_h,
                     std::vector<RemapPoint> *left_map,
                     std::vector<RemapPoint> *right_map);

} // namespace base
} // namespace dsc

#endif // DSC_BASE_RECTIFY_HPP
