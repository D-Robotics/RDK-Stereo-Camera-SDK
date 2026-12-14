/**
 * @file RDKS100.cpp
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "devices/pipeline/RDKS100/RDKS100.h"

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
// Use the same SC132GS ID register and value as dsc-detect-camera.
// SC132GS 的 ID 寄存器和值与 dsc-detect-camera 一致。
constexpr uint16_t kChipIdReg = 0x3107;
constexpr uint16_t kChipId    = 0x0132;

// ISP, YNR and PYM use hardware 1, matching the BSP ISP-YNR-PYM flow.
// ISP、YNR、PYM 使用硬件 1，与 BSP 的 ISP-YNR-PYM 通路一致。
constexpr uint32_t kIspHwId = 1;
constexpr uint32_t kYnrHwId = 1;
constexpr uint32_t kPymHwId = 1;

// Start at slot 4 (BSP isp1_next_slot_id); starting at 0 left the nodes unbound.
// 从槽位 4（BSP 的 isp1_next_slot_id 起始值）分配；从 0 开始会导致节点绑定不上。
constexpr uint32_t kIspSlotBase = 4;

int64_t trigger_ts_ns(const hbn_frame_info_t &info)
{
    return static_cast<int64_t>(info.trig_tv.tv_sec) * 1000000000LL +
           static_cast<int64_t>(info.trig_tv.tv_usec) * 1000LL;
}

// Estimate the exposure midpoint from the trigger and frame-start times.
// The IMU tracker uses the trigger edge itself.
// 用触发时间和帧开始时间估算曝光中点；IMU 跟踪器使用触发沿本身。
uint64_t frame_ts_ns(const hbn_frame_info_t &info)
{
    const int64_t trigger_ns = trigger_ts_ns(info);
    const int64_t frame_start_ns = static_cast<int64_t>(info.tv.tv_sec) * 1000000000LL +
                                   static_cast<int64_t>(info.tv.tv_usec) * 1000LL;
    if(trigger_ns <= 0 || frame_start_ns <= trigger_ns)return static_cast<uint64_t>(trigger_ns > 0 ? trigger_ns : 0);
    return static_cast<uint64_t>(trigger_ns + (frame_start_ns - trigger_ns) / 2);
}

// Grow the target until it covers the sensor aspect at the 16-aligned PYM
// lattice; PYM only scales uniformly, so this lattice is the GDC input.
// 把目标撑到刚好覆盖源图比例的 16 对齐 PYM 格点；PYM 只能等比缩放，
// 该格点即 GDC 输入尺寸。
uint32_t pym_need(uint32_t src_w, uint32_t src_h,
                  uint32_t dst_w, uint32_t dst_h, int angle)
{
    uint32_t target_w = dst_w;
    uint32_t target_h = dst_h;
    if(angle == 90 || angle == 270){
        const uint32_t tmp = target_w;
        target_w = target_h;
        target_h = tmp;
    }

    uint32_t a = src_w, b = src_h;
    while(b){
        const uint32_t r = a % b;
        a = b;
        b = r;
    }
    const uint32_t ratio_w = src_w / a;
    const uint32_t ratio_h = src_h / a;
    const uint32_t kw = (target_w + ratio_w - 1) / ratio_w;
    const uint32_t kh = (target_h + ratio_h - 1) / ratio_h;
    uint32_t k = std::max(kw, kh);
    k = (k + 15u) / 16u * 16u;
    if(k > a)k = a;   // the sensor itself is ratio_w*a x ratio_h*a
    return k;
}

void pym_size(uint32_t src_w, uint32_t src_h, uint32_t k,
              uint32_t &out_w, uint32_t &out_h)
{
    uint32_t a = src_w, b = src_h;
    while(b){
        const uint32_t r = a % b;
        a = b;
        b = r;
    }
    out_w = (src_w / a) * k;
    out_h = (src_h / a) * k;
}

// Scale intrinsics from the sensor size to the PYM output size. PYM keeps the
// sensor aspect, so one factor applies to both axes.
// 把内参从 sensor 尺寸换算到 PYM 输出尺寸；PYM 保持源图比例，两轴用同一系数。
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

} // namespace

struct Pipeline::Impl {
    bool probed     = false;
    bool inited = false;
    bool hb_mem_opened = false;

    static constexpr std::size_t kStreams = static_cast<std::size_t>(VflowType::Num);

    struct CamHw {
        camera_handle_t    cam_fd  = 0;
        hbn_vnode_handle_t vin = 0, isp = 0, ynr = 0, pym = 0, gdc = 0;
        hb_mem_common_buf_t gdc_bin{};
        hbn_vflow_handle_t vflow    = 0;
        uint32_t           isp_slot    = 0;
        int  mipi_rx = -1, reset_gpio = -1, i2c_bus = -1;
        uint8_t i2c_addr = 0;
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

    // The native stream is the raw ISP output at sensor size, so it needs no
    // resize, rotation or noise reduction. It is read from the ISP DDR output.
    // 原生流是 ISP 原始输出，尺寸即传感器尺寸，不做缩放、旋转或去噪，
    // 直接从 ISP 的 DDR 输出取帧。
    if(cfg.native_enable){
        if(!cfg.native_output_width || !cfg.native_output_height)return Status::ParamError;
        if(native_cal == nullptr)return Status::ParamError;
        if(cfg.native_output_width != cfg.sensor_width ||
           cfg.native_output_height != cfg.sensor_height)
            return Status::Unsupported;
    }

    if(cfg.rectify_enable){
        if(!cfg.rectify_output_width || !cfg.rectify_output_height)return Status::ParamError;
        if(rectify_cal == nullptr)return Status::ParamError;
    }

    int install_angle = 0;
    if(cfg.rectify_enable){
        install_angle =
            ((rectify_cal->install_angle % 360) + 360) % 360;
        if(install_angle % 90 != 0)return Status::ParamError;
    }

    constexpr std::size_t eyes = static_cast<std::size_t>(CamIndex::Num);

    hb_mem_module_open();
    impl_->hb_mem_opened = true;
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
        impl_->cam[i].isp_slot   = kIspSlotBase + static_cast<uint32_t>(i);
    }

    for(std::size_t i = 0; i < eyes; i++){
        // Use the S100 dual-sensor preset for MIPI timing; X5 uses a link clock of 1200.
        // MIPI 时序沿用 S100 双目配置；X5 的链路时钟为 1200。
        int ret = camera_open(
            &impl_->cam[i].cam_fd,
            impl_->cam[i].i2c_addr,
            impl_->input_w, impl_->input_h, cfg.fps,
            cfg.line_length, cfg.frame_length,
            2400, 20, 1, cfg.tuning_file);

        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    for(std::size_t i = 0; i < eyes; i++){
        int ret = vin_open(
            &impl_->cam[i].vin,
            impl_->cam[i].mipi_rx,
            impl_->input_w, impl_->input_h, cfg.fps);
        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    for(std::size_t i = 0; i < eyes; i++){
        int ret = isp_open(
            &impl_->cam[i].isp,
            impl_->input_w, impl_->input_h,
            kIspHwId, impl_->cam[i].isp_slot, cfg.fps,
            cfg.rectify_enable ? 1 : 0, cfg.native_enable ? 1 : 0);
        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    if(rectify_stream.enabled){
        // YNR (2D/3D denoise) sits between ISP and PYM; PYM pre-scales to the
        // sensor-aspect lattice and GDC produces the exact rectify output size.
        // YNR（2D/3D 去噪）位于 ISP 与 PYM 之间；PYM 等比预缩放到传感器比例的
        // 格点，GDC 输出精确的矫正尺寸。
        const uint32_t k = pym_need(impl_->input_w, impl_->input_h,
                                    rectify_stream.width, rectify_stream.height,
                                    install_angle);
        uint32_t pym_w = 0, pym_h = 0;
        pym_size(impl_->input_w, impl_->input_h, k, pym_w, pym_h);

        for(std::size_t i = 0; i < eyes; i++){
            int ret = ynr_open(
                &impl_->cam[i].ynr,
                impl_->input_w, impl_->input_h,
                kYnrHwId, impl_->cam[i].isp_slot);
            if(ret){
                deinit();
                return Status::HwError;
            }
        }

        for(std::size_t i = 0; i < eyes; i++){
            int ret = pym_open(
                &impl_->cam[i].pym,
                impl_->input_w, impl_->input_h,
                pym_w, pym_h,
                kPymHwId, impl_->cam[i].isp_slot);
            if(ret){
                deinit();
                return Status::HwError;
            }
        }

        StereoImuModel cal = *rectify_cal;
        scale_calibration(cal, static_cast<double>(pym_w) / impl_->input_w);
        std::vector<RemapPoint> rectify_left, rectify_right;
        const Status st = base::stereo_rectify(&cal, pym_w, pym_h,
                                               rectify_stream.width, rectify_stream.height,
                                               &rectify_left, &rectify_right);
        if(st != Status::Ok){
            deinit();
            return st;
        }
        *rectify_cal = cal;

        for(std::size_t i = 0; i < eyes; i++){
            const bool left_eye = i == static_cast<std::size_t>(CamIndex::Left);
            const auto &grid = left_eye ? rectify_left : rectify_right;
            if(gdc_open(&impl_->cam[i].gdc, &impl_->cam[i].gdc_bin,
                        grid.data(), pym_w, pym_h,
                        rectify_stream.width, rectify_stream.height) != 0){
                deinit();
                return Status::HwError;
            }
        }
    }

    for(std::size_t i = 0; i < eyes; i++){
        auto &camera = impl_->cam[i];
        if(vflow_build(&camera.vflow, camera.cam_fd,
                       camera.vin, camera.isp,
                       camera.ynr, camera.pym, camera.gdc) != 0){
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

        // Without a flow, close the nodes here. A flow only owns nodes already
        // added to it.
        // 尚无 flow 时在此关闭节点；flow 只接管已加入的节点。
        if(camera.vflow == 0){
            if(camera.vin)hbn_vnode_close(camera.vin);
            if(camera.isp)hbn_vnode_close(camera.isp);
            if(camera.ynr)hbn_vnode_close(camera.ynr);
            if(camera.pym)hbn_vnode_close(camera.pym);
            if(camera.gdc)hbn_vnode_close(camera.gdc);
        }
        teardown_cam(camera.vflow, camera.cam_fd);

        if(camera.gdc_bin.fd != 0)
            hb_mem_free_buf(camera.gdc_bin.fd);
        camera.gdc_bin = hb_mem_common_buf_t{};

        camera.cam_fd = 0;
        camera.vin = 0;
        camera.isp = 0;
        camera.ynr = 0;
        camera.pym = 0;
        camera.gdc = 0;
        camera.vflow = 0;
    }

    // Reset after the flows are gone so controlled sensors can be probed again.
    // 采集流销毁后再复位，让受控传感器可再次被探测。
    for(std::size_t i = 0; i < eyes; i++){
        if(impl_->cam[i].reset_gpio >= 0)
            sensor_power(impl_->cam[i].reset_gpio, 1);
    }

    impl_->inited = false;
    if(impl_->hb_mem_opened){
        hb_mem_module_close();
        impl_->hb_mem_opened = false;
    }
}

Status Pipeline::start(CamIndex first)
{
    if(!impl_->inited)
        return Status::ParamError;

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
                           uint64_t *trigger_ns,
                           uint32_t timeout_ms)
{
    if(y == nullptr || uv == nullptr || timestamp_ns == nullptr || trigger_ns == nullptr ||
       !impl_->inited)
        return Status::ParamError;
    if(type != VflowType::Native && type != VflowType::Rectify)
        return Status::ParamError;

    const std::size_t i = static_cast<std::size_t>(idx);
    const std::size_t s = static_cast<std::size_t>(type);
    if(!impl_->stream[s].enabled)
        return Status::ParamError;

    auto &c = impl_->cam[i];

    // Native comes from the ISP DDR output (group fetch); rectify from GDC (single).
    // 原生流取自 ISP 的 DDR 输出（按组取帧）；矫正流取自 GDC（单帧）。
    hbn_vnode_image_t img;
    hbn_vnode_image_group_t grp;
    memset(&img, 0, sizeof(img));
    memset(&grp, 0, sizeof(grp));
    const bool grouped = (type == VflowType::Native);

    if(grouped){
        if(hbn_vnode_getframe_group(c.isp, 0, timeout_ms, &grp) != 0)
            return Status::Timeout;
    }
    else if(c.gdc == 0 || hbn_vnode_getframe(c.gdc, 0, timeout_ms, &img) != 0){
        return Status::Timeout;
    }

    const hb_mem_graphic_buf_t &buf =
        grouped ? grp.buf_group.graph_group[0] : img.buffer;

    // Invalidate CPU cache lines before reading buffers written by hardware.
    // 读取硬件写入的缓冲区前，先使对应的 CPU 缓存行失效。
    if(buf.virt_addr[0] != nullptr)
        hb_mem_invalidate_buf_with_vaddr((uint64_t)buf.virt_addr[0], buf.size[0]);
    if(buf.plane_cnt > 1 && buf.virt_addr[1] != nullptr)
        hb_mem_invalidate_buf_with_vaddr((uint64_t)buf.virt_addr[1], buf.size[1]);

    if((uint32_t)buf.width != width || (uint32_t)buf.height != height){
        if(grouped)hbn_vnode_releaseframe_group(c.isp, 0, &grp);
        else       hbn_vnode_releaseframe(c.gdc, 0, &img);
        return Status::ParamError;
    }

    // Without an LPWM edge, the frame cannot be paired with IMU samples. Do not substitute another clock.
    // 缺少 LPWM 触发沿就无法与 IMU 采样对齐，不能用其他时钟补时间戳。
    const int64_t trigger_value_ns = trigger_ts_ns(grouped ? grp.info : img.info);
    const uint64_t ts_ns = frame_ts_ns(grouped ? grp.info : img.info);
    if(ts_ns == 0){
        if(grouped)hbn_vnode_releaseframe_group(c.isp, 0, &grp);
        else       hbn_vnode_releaseframe(c.gdc, 0, &img);
        return Status::HwError;
    }

    for(uint32_t r = 0; r < height; ++r)
        memcpy(y + (std::size_t)r * y_stride,
               buf.virt_addr[0] + (std::size_t)r * buf.stride, width);
    if(buf.plane_cnt > 1 && buf.virt_addr[1] != nullptr)
        for(uint32_t r = 0; r < height / 2; ++r)
            memcpy(uv + (std::size_t)r * uv_stride,
                   buf.virt_addr[1] + (std::size_t)r * buf.stride, width);

    *timestamp_ns = ts_ns;
    *trigger_ns = static_cast<uint64_t>(trigger_value_ns > 0 ? trigger_value_ns : 0);

    if(grouped)hbn_vnode_releaseframe_group(c.isp, 0, &grp);
    else       hbn_vnode_releaseframe(c.gdc, 0, &img);
    return Status::Ok;
}

} // namespace pipeline
} // namespace dsc
