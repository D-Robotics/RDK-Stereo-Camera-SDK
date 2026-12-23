/**
 * @file pipeline.hpp
 * @brief Platform-independent stereo camera pipeline interface.
 * @brief 与平台无关的双目相机流水线接口。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#ifndef DSC_DEVICES_PIPELINE_PIPELINE_HPP
#define DSC_DEVICES_PIPELINE_PIPELINE_HPP

#include <cstddef>
#include <cstdint>
#include <memory>

#include "types.hpp"

#include "devices/pipeline/trigger_pulse.h"

namespace dsc {
namespace pipeline {

// High time of the LPWM trigger pulse that drives both the camera trigger and the IMU FSYNC input, in ns.
// 同时驱动相机触发和 IMU FSYNC 输入的 LPWM 触发脉冲高电平时长，单位纳秒。
constexpr uint64_t kTriggerPulseNs = DSC_TRIGGER_PULSE_US * 1000ULL;

// Serialize calls on the same instance; Pipeline is not thread-safe.
// Pipeline 不是线程安全的；同一实例的调用必须串行。
class Pipeline {
public:
    // The first chip-ID match in bus_list wins for each eye. Probe only; no stream is allocated.
    // 每目采用 bus_list 中首个芯片 ID 匹配的总线。这里仅探测，不创建采集流。
    Pipeline(uint8_t left_addr, uint8_t right_addr,
             const uint8_t *bus_list, std::size_t bus_num);
    ~Pipeline();

    Pipeline(const Pipeline &)            = delete;
    Pipeline &operator=(const Pipeline &) = delete;

    // True only if both sensors were found.
    // 仅在探测到双目传感器时为 true。
    explicit operator bool() const;

    Status init(const PipelineConfig &cfg, StereoImuModel *native_cal, StereoImuModel *rectify_cal);
    Status start(CamIndex first);
    void   stop();
    void   deinit();

    /**
     * Caller-owned NV12 buffers: y has height rows and uv has height / 2 rows;
     * strides are in bytes and may exceed the width. Width and height must match
     * the selected stream's configured output.
     * NV12 缓冲区由调用方分配：y 有 height 行，uv 有 height / 2 行；
     * 步长以字节为单位，可大于宽度。宽高必须与所选流配置的出图尺寸一致。
     *
     * timestamp_ns approximates the exposure midpoint; trigger_ns is the LPWM
     * edge used as the IMU FSYNC anchor. Both are in nanoseconds.
     * timestamp_ns 近似表示曝光中点；trigger_ns 是用于 IMU FSYNC 校时的 LPWM
     * 触发沿。两者单位均为纳秒。
     */
    Status get_frame(CamIndex idx, VflowType type,
                     uint8_t *y, uint8_t *uv,
                     uint32_t width, uint32_t height,
                     uint32_t y_stride, uint32_t uv_stride,
                     uint64_t *timestamp_ns,
                     uint64_t *trigger_ns,
                     uint32_t timeout_ms);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace pipeline
} // namespace dsc

#endif // DSC_DEVICES_PIPELINE_PIPELINE_HPP
