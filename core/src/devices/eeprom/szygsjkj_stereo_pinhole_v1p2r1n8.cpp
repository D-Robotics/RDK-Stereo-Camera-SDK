/**
 * @file szygsjkj_stereo_pinhole_v1p2r1n8.cpp
 * @brief YG_U211A: SZYGSJKJ stereo pinhole V1.2, 90 degrees, 8 distortion coefficients, no IMU.
 * @brief YG_U211A：SZYGSJKJ 双目针孔 V1.2，旋转 90 度，8 个畸变系数，无 IMU。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "devices/eeprom/eeprom.hpp"

#include <cstring>

namespace dsc {
namespace eeprom {
namespace {

constexpr uint8_t kHeader[] = {
    0x53, 0x5a, 0x59, 0x47, 0x53, 0x4a, 0x4b, 0x4a,  // "SZYGSJKJ"
    0x01, 0x00,   // stereo, no IMU 双目，无 IMU
    0x01, 0x02,   // V1.2
    0x01,         // rotation index 1 (90 deg) 旋转索引 1（90 度）
    0x08,         // 8 distortion coefficients 8 个畸变系数
    0x00,
};
constexpr uint16_t kChecksumOff = sizeof(kHeader);
constexpr uint8_t  kChecksumLen = 14;
constexpr uint16_t kRotationOff = 0x000C;
constexpr int kQuarterTurnDeg = 90;

constexpr uint16_t kLBlock  = 0x0010;
constexpr uint16_t kRBlock  = 0x0048;
constexpr uint16_t kStereoR = 0x008C;
constexpr uint16_t kStereoT = 0x00B0;
constexpr uint16_t kSize    = 0x00C0;

bool valid_header(const uint8_t *buf)
{
    if(memcmp(buf, kHeader, sizeof(kHeader)) != 0)return false;
    uint16_t sum = 0;
    for(uint8_t i = 0; i < kChecksumLen; i++)sum += buf[i];
    return (sum % 255) + 1 == buf[kChecksumOff];
}

bool probe(Source &source)
{
    uint8_t buf[kChecksumOff + 1];
    const Status st = std::visit([&](auto *dev){
        return dev->readBurst16(0x0000, buf, sizeof(buf));
    }, source);
    return st == Status::Ok && valid_header(buf);
}

double read_float(const uint8_t *buf, uint16_t off)
{
    float v;
    memcpy(&v, buf + off, sizeof(v));
    return v;
}

void read_intrinsics(const uint8_t *buf, CameraIntrinsics *cam, uint16_t off)
{
    cam->fx = read_float(buf, off + 0x08);
    cam->fy = read_float(buf, off + 0x0C);
    cam->cx = read_float(buf, off + 0x10);
    cam->cy = read_float(buf, off + 0x14);

    cam->K[0] = cam->fx;
    cam->K[2] = cam->cx;
    cam->K[4] = cam->fy;
    cam->K[5] = cam->cy;
    cam->K[8] = 1.0;

    cam->dist_model = DistModel::Pinhole;
    for(uint8_t i = 0; i < 8; i++)
        cam->dist_coeffs[i] = read_float(buf, off + 0x18 + i * 4);
}

Status read(Source &source, StereoImuModel *out)
{
    if(!out)return Status::ParamError;
    uint8_t buf[kSize];
    const Status st = std::visit([&](auto *dev){
        return dev->readBurst16(0x0000, buf, sizeof(buf));
    }, source);
    if(st != Status::Ok)return st;
    if(!valid_header(buf))return Status::HwError;

    *out = StereoImuModel{};
    read_intrinsics(buf, &out->cam_left,  kLBlock);
    read_intrinsics(buf, &out->cam_right, kRBlock);
    out->install_angle = static_cast<int>(buf[kRotationOff]) * kQuarterTurnDeg;

    // V1.2 stores the right pose in the left frame. Invert it for the SDK's right reference.
    // V1.2 存储右目在左目坐标系下的位姿。SDK 以右目为参考，取逆得到左目位姿。
    double t[3];
    for(int i = 0; i < 3; i++)t[i] = read_float(buf, kStereoT + i * 4);
    for(int i = 0; i < 3; i++){
        out->cam_right_R[i * 3 + i] = 1.0;
        for(int j = 0; j < 3; j++){
            const double r = read_float(buf, kStereoR + (j * 3 + i) * 4);
            out->cam_left_R[i * 3 + j] = r;
            out->cam_left_T[i] -= r * t[j];
        }
    }
    return Status::Ok;
}

} // namespace

extern const ModelDesc kSZYGSJKJStereoPinholeV1P2R1N8 = {
    "SZYGSJKJ Stereo Pinhole V1.2 Rotate-90-deg 8-Distortion-parameters",
    "- Calibration manufacturer:    SZYGSJKJ\n"
    "- Distortion model:            Pinhole-8-parameters [k1,k2,p1,p2,k3,k4,k5,k6],\n"
    "- Calibration version:         V1.2\n"
    "- Device Type:                 Stereo Camera\n"
    "- Rotating installation angle: 90 degrees\n",
    probe,
    read,
};

DSC_EEPROM_REGISTER_MODEL(kSZYGSJKJStereoPinholeV1P2R1N8);

} // namespace eeprom
} // namespace dsc
