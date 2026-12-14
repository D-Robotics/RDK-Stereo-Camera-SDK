/**
 * @file rectify.cpp
 * @brief Generate fixed-size stereo rectification grids. 生成固定输出尺寸的双目校正网格。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "base/rectify/rectify.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace dsc {
namespace base {
namespace {

cv::Rect2d centered_view(const cv::Mat_<cv::Vec2f> &left_map,
                         const cv::Mat_<cv::Vec2f> &right_map,
                         double cx, double cy)
{
    const cv::Size size = left_map.size();
    if(!(cx >= 0 && cx <= size.width - 1.0 && cy >= 0 && cy <= size.height - 1.0))
        return {};

    const int x0 = static_cast<int>(std::floor(cx));
    const int x1 = static_cast<int>(std::ceil(cx));
    int left = 0, right = size.width - 1;
    int top = static_cast<int>(std::ceil(cy)), bottom = top - 1;
    cv::Rect2d best;

    // Add rows nearest to cy first, intersecting their valid spans around cx.
    // 从主点向上下扩展，每加一行就收紧左右目共用的有效宽度。
    while(top > 0 || bottom + 1 < size.height){
        const bool add_top = top > 0 &&
            (bottom + 1 == size.height || cy - (top - 1) <= (bottom + 1) - cy);
        const int y = add_top ? --top : ++bottom;
        const auto *left_row = left_map.ptr<cv::Vec2f>(y);
        const auto *right_row = right_map.ptr<cv::Vec2f>(y);
        const auto valid = [&](int x){
            // Both maps mark out-of-source samples as (-1, -1).
            return left_row[x][0] >= 0 && right_row[x][0] >= 0;
        };
        if(!valid(x0) || !valid(x1))
            break;
        for(int x = x0 - 1; x >= left; --x){
            if(!valid(x)){
                left = x + 1;
                break;
            }
        }
        for(int x = x1 + 1; x <= right; ++x){
            if(!valid(x)){
                right = x - 1;
                break;
            }
        }

        // Bounds are in pixel-center coordinates, so the center can be fractional.
        // 边界用像素中心坐标表示，主点有小数时也能精确居中。
        const double hw = std::min(cx - left, right - cx);
        const double hh = std::min(cy - top, bottom - cy);
        if(hw > 0 && hh > 0 && 4 * hw * hh > best.area())
            best = {cx - hw, cy - hh, 2 * hw, 2 * hh};
    }
    return best;
}

} // namespace

Status stereo_rectify(StereoImuModel *cal,
                      uint32_t src_w, uint32_t src_h,
                      uint32_t dst_w, uint32_t dst_h,
                      std::vector<RemapPoint> *left_map_,
                      std::vector<RemapPoint> *right_map_)
{
    if(!cal || !left_map_ || !right_map_ || left_map_ == right_map_)
        return Status::ParamError;
    // cv::remap requires nonempty dimensions smaller than 32767.
    if(!src_w || !src_h || !dst_w || !dst_h ||
        std::max({src_w, src_h, dst_w, dst_h}) >= 32767)
        return Status::ParamError;

    // -------------------- Initial identity grid --------------------
    // -------------------- 初始恒等网格 --------------------
    cv::Mat_<cv::Vec2f> left_map(src_h, src_w), right_map(src_h, src_w);
    for(int y = 0; y < left_map.rows; ++y){
        for(int x = 0; x < left_map.cols; ++x)
            left_map(y, x) = right_map(y, x) = cv::Vec2f(x, y);
    }

    // -------------------- Rotate Grid --------------------
    // -------------------- 旋转网格 --------------------
    const int angle = (cal->install_angle % 360 + 360) % 360;
    if(angle % 90 != 0) return Status::ParamError;

    if(angle != 0){
        const auto rotation = angle == 90 ? cv::ROTATE_90_CLOCKWISE :
                              angle == 180 ? cv::ROTATE_180 : cv::ROTATE_90_COUNTERCLOCKWISE;
        cv::rotate(left_map, left_map, rotation);
        cv::rotate(right_map, right_map, rotation);
    }

    // -------------------- Undistort and Rectify Grid --------------------
    // -------------------- 去畸变和立体矫正网格 --------------------
    const DistModel model = cal->cam_left.dist_model;
    if(cal->cam_right.dist_model != model ||
        (model != DistModel::Pinhole && model != DistModel::Fisheye))
        return Status::ParamError;
    const bool fisheye = model == DistModel::Fisheye;
    const int dist_count = fisheye ? 4 : 8;
    const cv::Matx33d left_K(cal->cam_left.K), right_K(cal->cam_right.K);
    const cv::Mat left_D(dist_count, 1, CV_64F, cal->cam_left.dist_coeffs);
    const cv::Mat right_D(dist_count, 1, CV_64F, cal->cam_right.dist_coeffs);

    // Convert sensor-to-reference poses to the left-to-right pose.
    // 将两目的参考系外参换算成左目到右目。
    const cv::Matx33d left_R(cal->cam_left_R), right_R(cal->cam_right_R);
    const cv::Vec3d left_T(cal->cam_left_T), right_T(cal->cam_right_T);
    const cv::Matx33d R = right_R.t() * left_R;
    const cv::Vec3d T = right_R.t() * (left_T - right_T);

    const cv::Size grid_size = left_map.size();
    cv::Matx33d left_rect_R, right_rect_R;
    cv::Mat left_P, right_P, Q;
    if(fisheye)
        cv::fisheye::stereoRectify(left_K, left_D, right_K, right_D, grid_size, R, T,
                                  left_rect_R, right_rect_R, left_P, right_P, Q,
                                  cv::fisheye::CALIB_ZERO_DISPARITY);
    else
        cv::stereoRectify(left_K, left_D, right_K, right_D, grid_size, R, T,
                          left_rect_R, right_rect_R, left_P, right_P, Q,
                          cv::CALIB_ZERO_DISPARITY, 0.0);

    // Compose the rectification map with this eye's rotated grid.
    // 用校正采样表查各自的旋转网格，得到 GDC 原图坐标。
    const auto rectify_grid = [&](cv::Mat_<cv::Vec2f> &map, const cv::Matx33d &rect_R,
                                  const cv::Matx33d &K, const cv::Mat &D, const cv::Mat &P){
        cv::Mat mx, my;
        if(fisheye)
            cv::fisheye::initUndistortRectifyMap(K, D, rect_R, P, grid_size, CV_32FC1, mx, my);
        else
            cv::initUndistortRectifyMap(K, D, rect_R, P, grid_size, CV_32FC1, mx, my);

        cv::Mat_<cv::Vec2f> rectified;
        cv::remap(map, rectified, mx, my, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(-1, -1));
        // Keep the exact valid region: remap can blend across the boundary.
        // 保留精确的有效范围，避免边缘的插值结果被误判为有效坐标。
        const cv::Mat invalid = ~((mx >= 0) & (mx <= grid_size.width - 1) &
                                  (my >= 0) & (my <= grid_size.height - 1));
        rectified.setTo(cv::Scalar(-1, -1), invalid);
        map = rectified;
    };
    rectify_grid(left_map, left_rect_R, left_K, left_D, left_P);
    rectify_grid(right_map, right_rect_R, right_K, right_D, right_P);

    // -------------------- Select Maximum View --------------------
    // -------------------- 以内参主点为取景框中心，选取最大取景框范围 --------------------
    const double cx = left_P.at<double>(0, 2), cy = left_P.at<double>(1, 2);
    const cv::Rect2d view = centered_view(left_map, right_map, cx, cy);
    if(view.empty())
        return Status::Unsupported;

    // -------------------- Crop out the largest (dst_w, dst_h) area in the viewfinder --------------------
    // -------------------- 在取景框内，以主点为中心裁出与目标宽高比相同的最大区域 --------------------
    const double scale = std::min(view.width / dst_w, view.height / dst_h);
    const double crop_w = dst_w * scale;
    const double crop_h = dst_h * scale;
    const cv::Rect2d crop(cx - crop_w * 0.5, cy - crop_h * 0.5, crop_w, crop_h);

    // -------------------- Proportionally scale the left and right grids in the crop to the target size, and output the final MAP --------------------
    // -------------------- 将 crop 内的左右网格等比缩放到目标尺寸，输出最终 MAP --------------------

    cv::Mat_<cv::Vec2f> crop_map(dst_h, dst_w);
    for(int y = 0; y < crop_map.rows; ++y){
        const double v = crop.y + (y + 0.5) * scale;
        for(int x = 0; x < crop_map.cols; ++x)
            crop_map(y, x) = cv::Vec2f(crop.x + (x + 0.5) * scale, v);
    }

    const auto resize_grid = [&](const cv::Mat_<cv::Vec2f> &map){
        cv::Mat_<cv::Vec2f> resized;
        cv::remap(map, resized, crop_map, cv::Mat(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
        std::vector<RemapPoint> output;
        output.reserve(resized.total());
        for(const auto &point : resized)
            output.push_back({point[0], point[1]});
        return output;
    };
    auto final_left = resize_grid(left_map);
    auto final_right = resize_grid(right_map);
    left_map_->swap(final_left);
    right_map_->swap(final_right);

    // -------------------- Write back internal and external parameters --------------------
    // -------------------- 回写内外参 --------------------
    const auto write_calibration = [&](CameraIntrinsics &camera, double *rotation,
                                       const cv::Mat &P, const cv::Matx33d &R_rect){
        // Invert the same half-pixel crop transform used by crop_map.
        // 按 crop_map 同一套半像素约定，将内参换算到输出坐标。
        camera.fx = P.at<double>(0, 0) / scale;
        camera.fy = P.at<double>(1, 1) / scale;
        camera.cx = (P.at<double>(0, 2) - crop.x) / scale - 0.5;
        camera.cy = (P.at<double>(1, 2) - crop.y) / scale - 0.5;
        camera.K[0] = camera.fx;
        camera.K[2] = camera.cx;
        camera.K[4] = camera.fy;
        camera.K[5] = camera.cy;

        // The rectified output is a pinhole image, so its model is pinhole and
        // its distortion coefficients are zero.
        // 矫正输出是针孔图像，因此模型为针孔、畸变系数为 0。
        camera.dist_model = DistModel::Pinhole;
        std::memset(camera.dist_coeffs, 0, sizeof(camera.dist_coeffs));

        // The virtual camera has the same center; only its axes rotate.
        // 虚拟相机只旋转坐标轴，平移不变。
        const cv::Matx33d R_out = cv::Matx33d(rotation) * R_rect.t();
        std::memcpy(rotation, R_out.val, sizeof(R_out.val));
    };
    write_calibration(cal->cam_left, cal->cam_left_R, left_P, left_rect_R);
    write_calibration(cal->cam_right, cal->cam_right_R, right_P, right_rect_R);

    return Status::Ok;
}

Status stereo_resize(StereoImuModel *cal,
                     uint32_t src_w, uint32_t src_h,
                     uint32_t dst_w, uint32_t dst_h,
                     std::vector<RemapPoint> *left_map,
                     std::vector<RemapPoint> *right_map)
{
    if(!left_map || !right_map || left_map == right_map || !src_w || !src_h || !dst_w || !dst_h)
        return Status::ParamError;

    const int angle = cal ? (cal->install_angle % 360 + 360) % 360 : 0;
    if(angle % 90 != 0) return Status::ParamError;

    const bool swap_axes = angle == 90 || angle == 270;
    const double w = swap_axes ? src_h : src_w;
    const double h = swap_axes ? src_w : src_h;
    const double scale = std::max(dst_w / w, dst_h / h);
    const double crop_x = (w - dst_w / scale) * 0.5;
    const double crop_y = (h - dst_h / scale) * 0.5;
    const double xmax = src_w - 1.0, ymax = src_h - 1.0;

    // Sample the largest centered crop at the target aspect ratio, then undo the install rotation.
    // 在安装朝向下对最大居中裁剪区等比采样，再逆转安装角。
    std::vector<RemapPoint> grid(static_cast<std::size_t>(dst_w) * dst_h);
    for(uint32_t y = 0; y < dst_h; ++y){
        const double sy = std::clamp(crop_y + (y + 0.5) / scale - 0.5, 0.0, h - 1.0);
        for(uint32_t x = 0; x < dst_w; ++x){
            const double sx = std::clamp(crop_x + (x + 0.5) / scale - 0.5, 0.0, w - 1.0);
            auto &p = grid[static_cast<std::size_t>(y) * dst_w + x];
            switch(angle){
            case 90:  p = {sy, ymax - sx}; break;
            case 180: p = {xmax - sx, ymax - sy}; break;
            case 270: p = {xmax - sy, sx}; break;
            default:  p = {sx, sy}; break;
            }
        }
    }
    // Same geometry, separate output grids. 几何相同，分别输出到两张网格。
    *left_map = grid;
    right_map->swap(grid);

    if(cal){
        // Calibration already uses the installed orientation; apply only crop and resize.
        // 标定已对应安装朝向，只换算裁剪和缩放。
        for(auto *camera : {&cal->cam_left, &cal->cam_right}){
            camera->K[0] = camera->fx *= scale;
            camera->K[4] = camera->fy *= scale;
            camera->K[2] = camera->cx = (camera->cx + 0.5 - crop_x) * scale - 0.5;
            camera->K[5] = camera->cy = (camera->cy + 0.5 - crop_y) * scale - 0.5;
        }
    }
    return Status::Ok;
}

} // namespace base
} // namespace dsc
