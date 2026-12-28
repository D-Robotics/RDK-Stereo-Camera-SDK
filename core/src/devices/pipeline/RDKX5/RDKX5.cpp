/**
 * @file RDKX5.cpp
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "devices/pipeline/RDKX5/RDKX5.h"

#include "devices/pipeline/pipeline.hpp"

#include "base/i2c/i2c.hpp"
#include "base/rectify/rectify.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace dsc {
namespace pipeline {

namespace {
// SC132GS chip ID: keep the register and value in sync with dsc-detect-camera.
// SC132GS 芯片 ID：寄存器和值须与 dsc-detect-camera 一致。
constexpr uint16_t kChipIdReg = 0x3107;
constexpr uint16_t kChipId    = 0x0132;
constexpr uint32_t kVinOutputChannel = 0;
constexpr uint32_t kIspOutputChannel = 0;
constexpr uint32_t kGdcOutputChannel = 0;

int64_t trigger_ts_ns(const hbn_frame_info_t &info)
{
    return static_cast<int64_t>(info.trig_tv.tv_sec) * 1000000000LL +
           static_cast<int64_t>(info.trig_tv.tv_usec) * 1000LL;
}

// Pick the VSE output size and channel: undo the install rotation, grow the target
// until it covers the sensor aspect, then use the smallest channel that fits.
// 计算 VSE 输出尺寸和通道：逆转安装角，把目标撑到刚好覆盖源图比例，再选能装下的最小通道。
uint32_t vse_output(bool native, int angle, uint32_t src_w, uint32_t src_h,
                    uint32_t dst_w, uint32_t dst_h,
                    uint32_t &out_w, uint32_t &out_h)
{
    uint32_t target_w = dst_w;
    uint32_t target_h = dst_h;
    if(angle == 90 || angle == 270){
        const uint32_t tmp = target_w;
        target_w = target_h;
        target_h = tmp;
    }

    // Snap the box to the sensor-aspect lattice so the VSE can scale without stretching:
    // the smallest multiple of the reduced sensor ratio that covers the target, kept
    // 16-aligned because the VSE output must be.
    // 把尺寸对齐到传感器比例的格点：取能覆盖目标的最小格点，并保持 16 对齐。
    uint32_t a = src_w, b = src_h;
    while(b){
        const uint32_t r = a % b;
        a = b;
        b = r;
    }
    const uint32_t ratio_w = src_w / a;
    const uint32_t ratio_h = src_h / a;
    uint32_t k = (target_w + ratio_w - 1) / ratio_w;
    const uint32_t k_height = (target_h + ratio_h - 1) / ratio_h;
    if(k_height > k)k = k_height;
    k = (k + 15u) / 16u * 16u;
    const uint32_t k_max = a;   // the sensor itself is ratio_w*a x ratio_h*a
    if(k > k_max)k = k_max;

    out_w = ratio_w * k;
    out_h = ratio_h * k;


    uint32_t channel = native ? 0 : 5;
    if(out_w <= 1280 && out_h <= 720)channel = native ? 4 : 3;
    else if(out_w <= 1920 && out_h <= 1080)channel = native ? 2 : 1;

    // Channel 5 only upscales; keep the source size and let GDC downscale.
    // 通道 5 只能放大，保持源尺寸，下采样交给 GDC。
    if(channel == 5 && out_w <= src_w && out_h <= src_h){
        out_w = src_w;
        out_h = src_h;
    }
    return channel;
}

// Scale intrinsics from the sensor size to the VSE output size. The VSE keeps the
// sensor aspect, so one factor applies to both axes.
// 把内参从 sensor 尺寸换算到 VSE 输出尺寸；VSE 保持源图比例，两轴用同一系数。
void scale_calibration(StereoImuModel &cal, double ratio)
{
    for(CameraIntrinsics *camera : {&cal.cam_left, &cal.cam_right}){
        camera->fx *= ratio;
        camera->fy *= ratio;
        camera->cx = (camera->cx + 0.5) * ratio - 0.5;
        camera->cy = (camera->cy + 0.5) * ratio - 0.5;
        camera->K[0] = camera->fx;
        camera->K[2] = camera->cx;
        camera->K[4] = camera->fy;
        camera->K[5] = camera->cy;
    }
}

// Approximate mid-exposure from the trigger edge and frame start; fall back to the trigger.
// 用触发沿与帧起点估算曝光中点；无法估算时退回触发时间。
uint64_t frame_ts_ns(const hbn_frame_info_t &info)
{
    const int64_t trigger_ns = trigger_ts_ns(info);
    const int64_t frame_start_ns = static_cast<int64_t>(info.tv.tv_sec) * 1000000000LL +
                                   static_cast<int64_t>(info.tv.tv_usec) * 1000LL;
    if(trigger_ns <= 0 || frame_start_ns <= trigger_ns)return static_cast<uint64_t>(trigger_ns > 0 ? trigger_ns : 0);
    return static_cast<uint64_t>(trigger_ns + (frame_start_ns - trigger_ns) / 2);
}

// Kernel CLOCK_REALTIME at the exposure midpoint: sys_timestamps and tv describe the same
// instant on the kernel and hardware clocks, so their difference is the pure clock offset.
// Only a frame start later than the trigger gives a usable pair; otherwise 0, so a frame whose
// tv is unusable cannot poison the caller's offset with a wrong clock reading.
// 曝光中点对应的内核实时钟时间：sys_timestamps 与 tv 描述同一时刻、分属内核钟与硬件钟，
// 两者之差即纯钟差。只有帧起点晚于触发沿时钟对才可用，否则返回 0，tv 不可用的帧
// 不会用错误的时钟读数污染调用方的钟差。
uint64_t frame_sys_ts_ns(const hbn_frame_info_t &info)
{
    const int64_t trigger_ns = trigger_ts_ns(info);
    const int64_t frame_start_ns = static_cast<int64_t>(info.tv.tv_sec) * 1000000000LL +
                                   static_cast<int64_t>(info.tv.tv_usec) * 1000LL;
    if(info.sys_timestamps == 0 || trigger_ns <= 0 || frame_start_ns <= trigger_ns)return 0;
    return static_cast<uint64_t>(static_cast<int64_t>(info.sys_timestamps) +
                                 static_cast<int64_t>(frame_ts_ns(info)) - frame_start_ns);
}

}

struct Pipeline::Impl {
    bool probed = false;
    bool inited = false;

    static constexpr std::size_t kStreams = static_cast<std::size_t>(VflowType::Num);

    // The first frame after start() carries kernel timestamps inconsistent with its hardware
    // timestamp (measured on RDK X5: +9.8 ms), so it is dropped and never reaches a caller.
    // start() 之后的第一帧，其内核时间戳与硬件时间戳不一致（X5 实测 +9.8 ms），
    // 直接丢弃，不交给调用方。
    bool drop_first_frame[static_cast<std::size_t>(CamIndex::Num)][kStreams] = {};

    struct CamHw {
        camera_handle_t    cam_fd  = 0;

        hbn_vnode_handle_t vin           = 0;
        hbn_vnode_handle_t isp           = 0;
        hbn_vnode_handle_t vse           = 0;
        hbn_vnode_handle_t gdc[kStreams] = {};
        hb_mem_common_buf_t gdc_bin[kStreams] = {};

        hbn_vflow_handle_t vflow    = 0;

        hbn_vnode_handle_t  out_node[kStreams] = {};
        uint32_t            out_chn[kStreams] = {};
        
        int  mipi_rx = -1, reset_gpio = -1, i2c_bus = -1;
        uint8_t i2c_addr = 0;   // 0 means not found. 0 表示未探测到。
    } cam[static_cast<std::size_t>(CamIndex::Num)];

    uint32_t input_w = 0, input_h = 0;

    struct Stream {
        bool     enabled = false;
        uint32_t width = 0;
        uint32_t height = 0;
    };
    Stream stream[kStreams] = {};
};

Pipeline::Pipeline(
    uint8_t left_addr, uint8_t right_addr,
    const uint8_t *bus_list, std::size_t bus_num)
    : impl_(std::make_unique<Impl>())
{
    for(std::size_t i = 0; i < bus_num; ++i){
        const uint8_t bus = bus_list[i];

        if(impl_->cam[static_cast<std::size_t>(CamIndex::Right)].i2c_addr == 0){
            base::I2cDevice dev(bus, right_addr);
            uint16_t id = 0;
            if(dev && dev.read16(kChipIdReg, &id) == Status::Ok && id == kChipId){
                impl_->cam[static_cast<std::size_t>(CamIndex::Right)].i2c_bus  = bus;
                impl_->cam[static_cast<std::size_t>(CamIndex::Right)].i2c_addr = right_addr;
            }
            dev.close();
        }
        if(impl_->cam[static_cast<std::size_t>(CamIndex::Left)].i2c_addr == 0){
            base::I2cDevice dev(bus, left_addr);
            uint16_t id = 0;
            if(dev && dev.read16(kChipIdReg, &id) == Status::Ok && id == kChipId){
                impl_->cam[static_cast<std::size_t>(CamIndex::Left)].i2c_bus  = bus;
                impl_->cam[static_cast<std::size_t>(CamIndex::Left)].i2c_addr = left_addr;
            }
            dev.close();
        }
    }

    impl_->probed = (impl_->cam[static_cast<std::size_t>(CamIndex::Right)].i2c_addr != 0 &&
                     impl_->cam[static_cast<std::size_t>(CamIndex::Left)].i2c_addr != 0);
}

Pipeline::~Pipeline()
{
    deinit();
}

Pipeline::operator bool() const { return impl_ && impl_->probed; }

Status Pipeline::init(const PipelineConfig &cfg, StereoImuModel *native_cal, StereoImuModel *rectify_cal)
{
    if(!impl_->probed)return Status::NotFound;
    if(impl_->inited)return Status::ParamError;
    if(!cfg.sensor_width || !cfg.sensor_height)return Status::ParamError;
    if(!cfg.native_enable && !cfg.rectify_enable)return Status::ParamError;
    if(cfg.native_enable){
        if(!cfg.native_output_width || !cfg.native_output_height)return Status::ParamError;
        if(native_cal == nullptr)return Status::ParamError;
    }
    if(cfg.rectify_enable){
        if(!cfg.rectify_output_width || !cfg.rectify_output_height)return Status::ParamError;
        if(rectify_cal == nullptr)return Status::ParamError;
    }

    const int install_angle =
        ((cfg.rectify_enable ? rectify_cal : native_cal)->install_angle % 360 + 360) % 360;
    if(install_angle % 90 != 0)return Status::ParamError;

    constexpr std::size_t eyes = static_cast<std::size_t>(CamIndex::Num);

    // Open the hbmem memory management module
    // 打开 hbmem 内存管理模块
    hb_mem_module_open();
    impl_->inited = true;

    impl_->input_w = cfg.sensor_width;
    impl_->input_h = cfg.sensor_height;

    auto &native_stream = impl_->stream[static_cast<std::size_t>(VflowType::Native)];
    native_stream.enabled = cfg.native_enable;
    native_stream.width   = cfg.native_output_width;
    native_stream.height  = cfg.native_output_height;

    auto &rectify_stream = impl_->stream[static_cast<std::size_t>(VflowType::Rectify)];
    rectify_stream.enabled = cfg.rectify_enable;
    rectify_stream.width   = cfg.rectify_output_width;
    rectify_stream.height  = cfg.rectify_output_height;

    // The probed I2C bus determines the wired MIPI receiver and reset GPIO.
    // 根据探测到的 I2C 总线确定 MIPI 接收端和复位 GPIO。
    for(std::size_t i = 0; i < eyes; i++){
        const int bus = impl_->cam[i].i2c_bus;
        if(bus < 0 || bus >= 32 || cfg.bus_mipi_rx[bus] == 0xFF){
            deinit();
            return Status::ParamError;
        }

        impl_->cam[i].mipi_rx    = cfg.bus_mipi_rx[bus];
        impl_->cam[i].reset_gpio = cfg.bus_reset_gpio[bus];
    }

    // Open Camera Node
    for(std::size_t i = 0; i < eyes; i++){
        // Fixed SC132GS link clock, settle and MCLK, independent of frame size.
        // SC132GS 的链路时钟、settle 和 MCLK 固定，不随帧尺寸变化。
        int ret = camera_open(
            &impl_->cam[i].cam_fd,
            impl_->cam[i].i2c_addr,
            impl_->input_w, impl_->input_h, cfg.fps,
            cfg.line_length, cfg.frame_length,
            1200, 20, 1, cfg.eeprom_addr, cfg.tuning_file);

        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    // Open VIN Node
    for(std::size_t i = 0; i < eyes; i++){
        int ret = vin_open(
            &impl_->cam[i].vin,
            impl_->cam[i].mipi_rx,
            impl_->input_w, impl_->input_h, cfg.fps, kVinOutputChannel);
        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    // Open ISP Node
    for(std::size_t i = 0; i < eyes; i++){
        int ret = isp_open(
            &impl_->cam[i].isp,
            impl_->input_w, impl_->input_h, kIspOutputChannel);
        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    // Calculate the VSE channels and output sizes for Native and Rectify.
    // 计算 Native 和 Rectify 的 VSE 通道和输出尺寸。
    uint32_t native_vse_width = 0, native_vse_height = 0, native_vse_chn = 0;
    uint32_t rectify_vse_width = 0, rectify_vse_height = 0, rectify_vse_chn = 0;
    if(native_stream.enabled)native_vse_chn = vse_output(
        true, install_angle,
        impl_->input_w, impl_->input_h,
        native_stream.width, native_stream.height,
        native_vse_width, native_vse_height);
    if(rectify_stream.enabled)rectify_vse_chn = vse_output(
        false, install_angle,
        impl_->input_w, impl_->input_h,
        rectify_stream.width, rectify_stream.height,
        rectify_vse_width, rectify_vse_height);

    // Open VSE Node
    for(std::size_t i = 0; i < eyes; i++){
        uint32_t enable[6] = {0, 0, 0, 0, 0, 0};
        uint32_t width[6]  = {0, 0, 0, 0, 0, 0};
        uint32_t height[6] = {0, 0, 0, 0, 0, 0};
        if(native_stream.enabled){
            enable[native_vse_chn] = 1;
            width[native_vse_chn]  = native_vse_width;
            height[native_vse_chn] = native_vse_height;
        }
        if(rectify_stream.enabled){
            enable[rectify_vse_chn] = 1;
            width[rectify_vse_chn]  = rectify_vse_width;
            height[rectify_vse_chn] = rectify_vse_height;
        }

        if(vse_open(&impl_->cam[i].vse, impl_->input_w, impl_->input_h,
                    enable[0], width[0], height[0],
                    enable[1], width[1], height[1],
                    enable[2], width[2], height[2],
                    enable[3], width[3], height[3],
                    enable[4], width[4], height[4],
                    enable[5], width[5], height[5]) != 0){
            deinit();
            return Status::HwError;
        }
    }

    // Calculate the GDC grid and tweak the virtual intrinsics.
    // 计算 GDC 网格并修改虚拟内参。
    std::vector<RemapPoint> native_left, native_right;
    std::vector<RemapPoint> rectify_left, rectify_right;

    if(native_stream.enabled){
        StereoImuModel cal = *native_cal;
        scale_calibration(cal, static_cast<double>(native_vse_width) / impl_->input_w);
        const Status st = base::stereo_resize(&cal, native_vse_width, native_vse_height,
                                              native_stream.width, native_stream.height,
                                              &native_left, &native_right);
        if(st != Status::Ok){
            deinit();
            return st;
        }
        *native_cal = cal;
    }

    if(rectify_stream.enabled){
        StereoImuModel cal = *rectify_cal;
        scale_calibration(cal, static_cast<double>(rectify_vse_width) / impl_->input_w);
        const Status st = base::stereo_rectify(&cal, rectify_vse_width, rectify_vse_height,
                                               rectify_stream.width, rectify_stream.height,
                                               &rectify_left, &rectify_right);
        if(st != Status::Ok){
            deinit();
            return st;
        }
        *rectify_cal = cal;
    }

    // Open GDC Node
    for(std::size_t i = 0; i < eyes; i++){
        const bool left_eye = i == static_cast<std::size_t>(CamIndex::Left);
        auto &camera = impl_->cam[i];

        if(native_stream.enabled){
            const auto &grid = left_eye ? native_left : native_right;
            const auto *points = reinterpret_cast<const point_t *>(grid.data());
            if(gdc_open(&camera.gdc[static_cast<std::size_t>(VflowType::Native)],
                        &camera.gdc_bin[static_cast<std::size_t>(VflowType::Native)],
                        points, native_vse_width, native_vse_height,
                        native_stream.width, native_stream.height, kGdcOutputChannel) != 0){
                deinit();
                return Status::HwError;
            }
        }

        if(rectify_stream.enabled){
            const auto &grid = left_eye ? rectify_left : rectify_right;
            const auto *points = reinterpret_cast<const point_t *>(grid.data());
            if(gdc_open(&camera.gdc[static_cast<std::size_t>(VflowType::Rectify)],
                        &camera.gdc_bin[static_cast<std::size_t>(VflowType::Rectify)],
                        points, rectify_vse_width, rectify_vse_height,
                        rectify_stream.width, rectify_stream.height, kGdcOutputChannel) != 0){
                deinit();
                return Status::HwError;
            }
        }
    }

    // Build each eye: VIN -> ISP -> VSE with two output channels, one per stream.
    for(std::size_t i = 0; i < eyes; i++){
        auto &camera = impl_->cam[i];
        const std::size_t native  = static_cast<std::size_t>(VflowType::Native);
        const std::size_t rectify = static_cast<std::size_t>(VflowType::Rectify);

        if(vflow_build(&camera.vflow, camera.cam_fd,
                       camera.vin, kVinOutputChannel, camera.isp, kIspOutputChannel,
                       camera.vse,
                       native_vse_chn,
                       native_stream.enabled ? camera.gdc[native] : 0, kGdcOutputChannel,
                       native_stream.enabled ? &camera.out_node[native] : nullptr,
                       native_stream.enabled ? &camera.out_chn[native] : nullptr,
                       rectify_vse_chn,
                       rectify_stream.enabled ? camera.gdc[rectify] : 0, kGdcOutputChannel,
                       rectify_stream.enabled ? &camera.out_node[rectify] : nullptr,
                       rectify_stream.enabled ? &camera.out_chn[rectify] : nullptr) != 0){
            deinit();
            return Status::HwError;
        }
    }

    return Status::Ok;
}

void Pipeline::deinit()
{
    if(!impl_->inited)
        return;

    constexpr std::size_t eyes = static_cast<std::size_t>(CamIndex::Num);

    for(std::size_t i = 0; i < eyes; i++){
        auto &camera = impl_->cam[i];
        teardown_cam(camera.vflow, camera.cam_fd);

        for(std::size_t s = 0; s < Impl::kStreams; ++s){
            if(camera.gdc_bin[s].fd != 0)
                hb_mem_free_buf(camera.gdc_bin[s].fd);
            camera.gdc_bin[s] = hb_mem_common_buf_t{};
            camera.gdc[s] = 0;
            camera.out_node[s] = 0;
            camera.out_chn[s] = 0;
        }

        camera.cam_fd = 0;
        camera.vin = 0;
        camera.isp = 0;
        camera.vse = 0;
        camera.vflow = 0;
    }

    // Reset after both flows are gone so controlled sensors can be probed again.
    // 两路采集流销毁后再复位，让受控传感器可再次被探测。
    for(std::size_t i = 0; i < eyes; i++){
        if(impl_->cam[i].reset_gpio >= 0)
            sensor_power(impl_->cam[i].reset_gpio, 1);
    }

    impl_->inited = false;
    hb_mem_module_close();
}

Status Pipeline::start(CamIndex first)
{
    if(!impl_->inited)
        return Status::ParamError;
    for(auto &eye : impl_->drop_first_frame)
        for(auto &drop : eye)
            drop = true;

    const std::size_t a = static_cast<std::size_t>(first);
    const std::size_t b = static_cast<std::size_t>(
        first == CamIndex::Right ? CamIndex::Left : CamIndex::Right);

    if(hbn_vflow_start(impl_->cam[a].vflow) != 0){
        deinit();
        return Status::HwError;
    }
    if(hbn_vflow_start(impl_->cam[b].vflow) != 0){
        deinit();
        return Status::HwError;
    }
    return Status::Ok;
}

void Pipeline::stop()
{
    if(!impl_->inited)
        return;

    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++)
        if(impl_->cam[i].vflow != 0)
            hbn_vflow_stop(impl_->cam[i].vflow);
}

Status Pipeline::get_frame(CamIndex idx, VflowType type,
                           uint8_t *y, uint8_t *uv,
                           uint32_t width, uint32_t height,
                           uint32_t y_stride, uint32_t uv_stride,
                           uint64_t *timestamp_ns,
                           uint64_t *sys_timestamp_ns,
                           uint64_t *trigger_ns,
                           uint32_t timeout_ms)
{
    if(y == nullptr || uv == nullptr || timestamp_ns == nullptr || sys_timestamp_ns == nullptr ||
       trigger_ns == nullptr || !impl_->inited)
        return Status::ParamError;
    if(type != VflowType::Native && type != VflowType::Rectify)
        return Status::ParamError;

    const std::size_t i = static_cast<std::size_t>(idx);
    const std::size_t s = static_cast<std::size_t>(type);
    if(!impl_->stream[s].enabled)
        return Status::ParamError;

    auto &c = impl_->cam[i];

    hbn_vnode_image_t img;
    memset(&img, 0, sizeof(img));
    if(hbn_vnode_getframe(c.out_node[s], c.out_chn[s], timeout_ms, &img) != 0)
        return Status::Timeout;

    if((uint32_t)img.buffer.width != width || (uint32_t)img.buffer.height != height){
        hbn_vnode_releaseframe(c.out_node[s], c.out_chn[s], &img);
        return Status::ParamError;
    }

    if(impl_->drop_first_frame[i][s]){
        impl_->drop_first_frame[i][s] = false;
        // The dropped frame still hands over its trigger edge: the timestamp tracker counts IMU
        // FSYNC packets from the first edge it is told about, so skipping it would shift every
        // IMU stamp by one frame period.
        // 被丢弃的帧仍交出触发沿：时间戳跟踪器从被告知的第一个沿起数 IMU FSYNC 包，
        // 漏掉它会让所有 IMU 时间戳整体晚一个帧周期。
        const int64_t dropped_trigger_ns = trigger_ts_ns(img.info);
        // Without a trigger edge the caller cannot anchor the tracker and every IMU stamp would
        // shift by one period; treat it like any other frame that has no trigger.
        // 没有触发沿时调用方无法锚定跟踪器，所有 IMU 时间戳会整体偏一个周期；
        // 与其他无触发沿的帧同样按硬件错误处理。
        if(dropped_trigger_ns <= 0){
            hbn_vnode_releaseframe(c.out_node[s], c.out_chn[s], &img);
            return Status::HwError;
        }
        *trigger_ns = static_cast<uint64_t>(dropped_trigger_ns);
        hbn_vnode_releaseframe(c.out_node[s], c.out_chn[s], &img);
        return Status::Timeout;
    }

    const int64_t trigger_value_ns = trigger_ts_ns(img.info);
    const uint64_t ts_ns = frame_ts_ns(img.info);
    if(ts_ns == 0){
        hbn_vnode_releaseframe(c.out_node[s], c.out_chn[s], &img);
        return Status::HwError;
    }

    for(uint32_t r = 0; r < height; ++r)
        memcpy(y + (std::size_t)r * y_stride,
               img.buffer.virt_addr[0] + (std::size_t)r * img.buffer.stride, width);
    for(uint32_t r = 0; r < height / 2; ++r)
        memcpy(uv + (std::size_t)r * uv_stride,
               img.buffer.virt_addr[1] + (std::size_t)r * img.buffer.stride, width);

    *timestamp_ns = ts_ns;
    *sys_timestamp_ns = frame_sys_ts_ns(img.info);
    *trigger_ns = static_cast<uint64_t>(trigger_value_ns > 0 ? trigger_value_ns : 0);

    hbn_vnode_releaseframe(c.out_node[s], c.out_chn[s], &img);
    return Status::Ok;
}

}
}
