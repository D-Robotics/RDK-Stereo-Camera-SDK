/**
 * @file trigger_pulse.h
 * @brief Width of the LPWM trigger pulse shared by the cameras and the IMU FSYNC input.
 * @brief 相机与 IMU FSYNC 输入共用的 LPWM 触发脉冲宽度。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#ifndef DSC_DEVICES_PIPELINE_TRIGGER_PULSE_H
#define DSC_DEVICES_PIPELINE_TRIGGER_PULSE_H

/* High time of the LPWM trigger pulse in microseconds: the platforms' vin.c use it for the
 * trigger phase, and the SDK uses it to place IMU samples latched on the falling edge back
 * on the rising edge the camera stamps use.
 * LPWM 触发脉冲的高电平时长（微秒）：各平台 vin.c 用它计算触发相位，SDK 用它把在下降沿锁存的
 * IMU 采样落回相机时间戳所用的上升沿。 */
#define DSC_TRIGGER_PULSE_US 1000U

#endif
