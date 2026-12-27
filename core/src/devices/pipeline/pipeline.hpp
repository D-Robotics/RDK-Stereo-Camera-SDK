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
     * sys_timestamp_ns is the kernel CLOCK_REALTIME reading for the same
     * instant as timestamp_ns. The caller must zero-initialise every output:
     * an output the call does not fill keeps that 0, which is how "not
     * reported" is encoded (sys_timestamp_ns without a usable kernel clock
     * pair, trigger_ns on a genuine timeout). On RDK X5 the first frame of
     * each eye after start() is discarded and reported as Timeout with
     * trigger_ns still set to its LPWM edge, so the caller can anchor the IMU
     * timestamp tracker on it.
     * timestamp_ns 近似表示曝光中点；trigger_ns 是用于 IMU FSYNC 校时的 LPWM
     * 触发沿。两者单位均为纳秒。sys_timestamp_ns 是与 timestamp_ns 同一瞬间
     * 的内核实时钟读数。调用方必须把所有输出预清零：本次调用未填写的输出保持
     * 该 0，"未上报"即由此表示（没有可用内核钟对时的 sys_timestamp_ns、真正
     * 超时时的 trigger_ns）。RDK X5 上 start() 之后每目的第一帧被丢弃，以
     * Timeout 返回，但 trigger_ns 仍是该帧的 LPWM 沿，调用方可据此锚定 IMU
     * 时间戳跟踪器。
     */
    Status get_frame(CamIndex idx, VflowType type,
                     uint8_t *y, uint8_t *uv,
                     uint32_t width, uint32_t height,
                     uint32_t y_stride, uint32_t uv_stride,
                     uint64_t *timestamp_ns,
                     uint64_t *sys_timestamp_ns,
                     uint64_t *trigger_ns,
                     uint32_t timeout_ms);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace pipeline
} // namespace dsc

#endif // DSC_DEVICES_PIPELINE_PIPELINE_HPP
