/**
 * @file RDKS100.cpp
 * S100 pipeline: one online chain VIN -> ISP -> YNR -> PYM1 produces the
 * source-resolution frame; a user-space bridge sends it to two M2M post PYMs
 * (one per stream). Each post PYM pre-scales to a power-of-two layer and the
 * stream's GDC does the remaining resize (within [1/2, 1]) plus rotation and,
 * for rectify, undistortion. When PYM alone can produce the native size (no
 * rotation, exact power-of-two scale), the native GDC is skipped.
 * S100 链路：VIN -> ISP -> YNR -> PYM1 在线产出源分辨率帧；用户态桥接把它分别
 * 送给两路 M2M 后级 PYM。后级 PYM 先按 2 的幂降采样，再由该路 GDC 完成剩余缩放
 * （比例在 [1/2, 1] 内）、旋转和（矫正流的）去畸变。若 PYM 直接就能得到原生尺寸
 * （无旋转且缩放恰为 2 的幂），则原生流省掉 GDC。
 *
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
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>

namespace dsc {
namespace pipeline {

namespace {
// Use the same SC132GS ID register and value as dsc-detect-camera.
// SC132GS 的 ID 寄存器和值与 dsc-detect-camera 一致。
constexpr uint16_t kChipIdReg = 0x3107;
constexpr uint16_t kChipId    = 0x0132;

// ISP, YNR and the main PYM use hardware 1, matching the BSP ISP-YNR-PYM flow.
// The post PYMs use hardware 0 and 4 (PYM4 has no online input, M2M is fine).
// ISP、YNR 和主 PYM 使用硬件 1，与 BSP 的 ISP-YNR-PYM 通路一致。
// 后级 PYM 用硬件 0 和 4（PYM4 不支持在线输入，M2M 没问题）。
constexpr uint32_t kIspHwId = 1;
constexpr uint32_t kYnrHwId = 1;
constexpr uint32_t kPymMainHwId = 1;
constexpr uint32_t kPymNativePostHwId = 0;
constexpr uint32_t kPymRectifyPostHwId = 4;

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
uint64_t frame_ts_ns(const hbn_frame_info_t &info, bool exposure_start)
{
    const int64_t trigger_ns = trigger_ts_ns(info);
    if(exposure_start)return static_cast<uint64_t>(trigger_ns > 0 ? trigger_ns : 0);
    const int64_t frame_start_ns = static_cast<int64_t>(info.tv.tv_sec) * 1000000000LL +
                                   static_cast<int64_t>(info.tv.tv_usec) * 1000LL;
    if(trigger_ns <= 0 || frame_start_ns <= trigger_ns)return static_cast<uint64_t>(trigger_ns > 0 ? trigger_ns : 0);
    return static_cast<uint64_t>(trigger_ns + (frame_start_ns - trigger_ns) / 2);
}

int norm_angle(int a)
{
    a %= 360;
    return a < 0 ? a + 360 : a;
}

// Scale intrinsics to a uniformly downscaled image (pixel-center convention).
// 把内参换算到等比缩小后的图像（像素中心约定）。
void scale_cal(StereoImuModel &cal, double s)
{
    for(auto *camera : {&cal.cam_left, &cal.cam_right}){
        camera->fx *= s;
        camera->fy *= s;
        camera->cx = (camera->cx + 0.5) * s - 0.5;
        camera->cy = (camera->cy + 0.5) * s - 0.5;
        camera->K[0] = camera->fx;
        camera->K[2] = camera->cx;
        camera->K[4] = camera->fy;
        camera->K[5] = camera->cy;
    }
}

// Shift intrinsics for a crop whose origin is (x, y) in the scaled image.
// 按缩放后图像上原点为 (x, y) 的裁剪平移内参。
void crop_cal(StereoImuModel &cal, uint32_t x, uint32_t y)
{
    for(auto *camera : {&cal.cam_left, &cal.cam_right}){
        camera->cx -= x;
        camera->cy -= y;
        camera->K[2] = camera->cx;
        camera->K[5] = camera->cy;
    }
}

struct Geom {
    bool enabled = false;
    uint32_t width = 0, height = 0;   // requested output size / 目标尺寸
    int angle = 0;
    bool pym_only = false;            // native output straight from a post PYM
    uint32_t layer = 0;               // power-of-two pre-scale layer
    uint32_t layer_w = 0, layer_h = 0;
    pym_plan_t plan{};                // post PYM output plan
};

/*
 * The post PYM only produces power-of-two layers (source >> layer) plus a 1:1
 * window. The GDC then does a uniform scale in (1/2, 1], rotation and the
 * remaining resize. The layer is picked so that the GDC uniform scale stays in
 * (1/2, 1]: layer = floor(log2(1 / s0)), where s0 is the largest target/source
 * ratio after swapping the target for 90/270 installation.
 * 后级 PYM 只产出 2 的幂图层（源尺寸 >> layer）和 1:1 窗口。GDC 再做 (1/2, 1] 的
 * 等比缩放、旋转和剩余缩放。层号按 GDC 等比缩放比落在 (1/2, 1] 选取：
 * layer = floor(log2(1 / s0))，s0 是 90/270 安装时交换目标宽高后最大的目标/源比例。
 */
Status compute_geom(uint32_t src_w, uint32_t src_h,
                    uint32_t target_w, uint32_t target_h, int angle,
                    bool native, Geom *geom)
{
    if((target_w & 1u) || (target_h & 1u))return Status::ParamError;
    angle = norm_angle(angle);
    if(angle % 90 != 0)return Status::ParamError;

    const bool swap = (angle == 90 || angle == 270);
    const double tw = swap ? target_h : target_w;
    const double th = swap ? target_w : target_h;
    const double s0 = std::max(tw / src_w, th / src_h);

    // PYM only downscales; a target larger than the source keeps the PYM at
    // 1:1 and lets the terminal GDC upscale, matching the X5 pipeline.
    // PYM 只能降采样；目标大于源时 PYM 保持 1:1，由末端 GDC 放大，与 X5 一致。
    int layer = 0;
    if(s0 <= 1.0 + 1e-9){
        double inv = 1.0 / s0;
        while(layer < 3 && inv >= 2.0){
            inv /= 2.0;
            ++layer;
        }
        if(inv >= 2.0)return Status::Unsupported;    // below source/16 / 小于源尺寸的 1/16
    }

    const uint32_t lw = (src_w >> layer) & ~1u;
    const uint32_t lh = (src_h >> layer) & ~1u;
    if(lw == 0 || lh == 0)return Status::Unsupported;

    const int sel = layer ? 1 : 0;
    const int pym_layer = layer ? layer - 1 : 0;

    const bool power_of_two =
        native && angle == 0 &&
        target_w <= lw && target_h <= lh &&
        (target_w == lw || target_h == lh);

    geom->enabled = true;
    geom->width = target_w;
    geom->height = target_h;
    geom->angle = angle;
    geom->layer = static_cast<uint32_t>(layer);
    geom->layer_w = lw;
    geom->layer_h = lh;
    geom->pym_only = power_of_two;

    if(power_of_two){
        /* PYM window: centered target-size crop of the layer at 1:1.
         * PYM 窗口：在该层上居中裁出目标尺寸，不缩放。 */
        geom->plan.out_w = target_w;
        geom->plan.out_h = target_h;
        geom->plan.region_w = target_w;
        geom->plan.region_h = target_h;
        geom->plan.start_x = (lw - target_w) / 2;
        geom->plan.start_y = (lh - target_h) / 2;
        geom->plan.sel = static_cast<uint32_t>(sel);
        geom->plan.layer = static_cast<uint32_t>(pym_layer);
    }else{
        /* PYM layer pass-through; the GDC does the rest.
         * PYM 原样输出该层；其余交给 GDC。 */
        geom->plan.out_w = lw;
        geom->plan.out_h = lh;
        geom->plan.region_w = lw;
        geom->plan.region_h = lh;
        geom->plan.start_x = 0;
        geom->plan.start_y = 0;
        geom->plan.sel = static_cast<uint32_t>(sel);
        geom->plan.layer = static_cast<uint32_t>(pym_layer);
    }
    return Status::Ok;
}

} // namespace

struct Pipeline::Impl {
    bool probed     = false;
    bool inited = false;
    bool hb_mem_opened = false;

    static constexpr std::size_t kStreams = static_cast<std::size_t>(VflowType::Num);

    struct CamHw {
        camera_handle_t    cam_fd  = 0;
        hbn_vnode_handle_t vin = 0, isp = 0, ynr = 0, pym1 = 0;
        hbn_vnode_handle_t pym[kStreams] = {};
        hbn_vnode_handle_t gdc[kStreams] = {};
        hb_mem_common_buf_t gdc_bin[kStreams] = {};
        hbn_vflow_handle_t vflow_main = 0;
        hbn_vflow_handle_t vflow_post[kStreams] = {};
        uint32_t           isp_slot    = 0;
        int  mipi_rx = -1, reset_gpio = -1, i2c_bus = -1;
        uint8_t i2c_addr = 0;
    } cam[static_cast<std::size_t>(CamIndex::Num)];

    uint32_t input_w = 0, input_h = 0;
    bool timestamp_exposure_start = false;

    struct Stream {
        bool     enabled = false;
        bool     pym_only = false;
        uint32_t width = 0;
        uint32_t height = 0;
    };
    Stream stream[kStreams] = {};

    std::atomic<bool> bridge_run{false};
    std::thread bridge;
    bool bridge_started = false;

    void bridge_loop()
    {
        constexpr std::size_t eyes = static_cast<std::size_t>(CamIndex::Num);
        const bool native_on = stream[static_cast<std::size_t>(VflowType::Native)].enabled;
        const bool rectify_on = stream[static_cast<std::size_t>(VflowType::Rectify)].enabled;

        while(bridge_run.load()){
            for(std::size_t i = 0; i < eyes; i++){
                auto &c = cam[i];
                if(c.pym1 == 0)continue;

                hbn_vnode_image_group_t grp;
                memset(&grp, 0, sizeof(grp));
                if(hbn_vnode_getframe_group(c.pym1, 0, 100, &grp) != 0)
                    continue;

                hbn_vnode_image_t img;
                memset(&img, 0, sizeof(img));
                img.info = grp.info;
                img.buffer = grp.buf_group.graph_group[0];

                // sendframe blocks until the post PYM takes the frame. The same
                // buffer handle goes to both post PYMs; no pixel copy.
                // sendframe 会阻塞到后级 PYM 接收该帧。两块后级 PYM 拿到的是同一个
                // buffer 句柄，不做像素拷贝。
                if(native_on && c.pym[0] != 0)
                    hbn_vnode_sendframe(c.pym[0], 0, &img);
                if(rectify_on && c.pym[1] != 0)
                    hbn_vnode_sendframe(c.pym[1], 0, &img);

                hbn_vnode_releaseframe_group(c.pym1, 0, &grp);
            }
        }
    }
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
    if(cfg.native_enable && (!cfg.native_output_width || !cfg.native_output_height || native_cal == nullptr))
        return Status::ParamError;
    if(cfg.rectify_enable && (!cfg.rectify_output_width || !cfg.rectify_output_height || rectify_cal == nullptr))
        return Status::ParamError;

    const std::size_t native_idx = static_cast<std::size_t>(VflowType::Native);
    const std::size_t rectify_idx = static_cast<std::size_t>(VflowType::Rectify);

    Geom native_geom, rectify_geom;
    Status st = Status::Ok;
    if(cfg.native_enable){
        st = compute_geom(cfg.sensor_width, cfg.sensor_height,
                          cfg.native_output_width, cfg.native_output_height,
                          native_cal->install_angle, true, &native_geom);
        if(st != Status::Ok)return st;
    }
    if(cfg.rectify_enable){
        st = compute_geom(cfg.sensor_width, cfg.sensor_height,
                          cfg.rectify_output_width, cfg.rectify_output_height,
                          rectify_cal->install_angle, false, &rectify_geom);
        if(st != Status::Ok)return st;
    }

    // Build the maps and output calibrations on the CPU first, so unsupported
    // geometries are rejected before any hardware is touched.
    // 先在 CPU 侧生成网格和输出标定，硬件未动前就拒绝不支持的尺寸。
    StereoImuModel native_cal_out, rectify_cal_out;
    std::vector<RemapPoint> native_left, native_right;
    std::vector<RemapPoint> rectify_left, rectify_right;

    if(cfg.native_enable){
        native_cal_out = *native_cal;
        scale_cal(native_cal_out, std::ldexp(1.0, -static_cast<int>(native_geom.layer)));
        if(native_geom.pym_only){
            crop_cal(native_cal_out, native_geom.plan.start_x, native_geom.plan.start_y);
        }else{
            st = base::stereo_resize(&native_cal_out,
                                     native_geom.layer_w, native_geom.layer_h,
                                     native_geom.width, native_geom.height,
                                     &native_left, &native_right);
            if(st != Status::Ok)return st;
        }
    }
    if(cfg.rectify_enable){
        rectify_cal_out = *rectify_cal;
        scale_cal(rectify_cal_out, std::ldexp(1.0, -static_cast<int>(rectify_geom.layer)));
        st = base::stereo_rectify(&rectify_cal_out,
                                  rectify_geom.layer_w, rectify_geom.layer_h,
                                  rectify_geom.width, rectify_geom.height,
                                  &rectify_left, &rectify_right);
        if(st != Status::Ok)return st;
    }

    constexpr std::size_t eyes = static_cast<std::size_t>(CamIndex::Num);

    hb_mem_module_open();
    impl_->hb_mem_opened = true;
    impl_->inited = true;

    impl_->input_w = cfg.sensor_width;
    impl_->input_h = cfg.sensor_height;
    impl_->timestamp_exposure_start = cfg.timestamp_exposure_start;

    auto &native_stream = impl_->stream[native_idx];
    native_stream.enabled = cfg.native_enable;
    native_stream.pym_only = native_geom.pym_only;
    native_stream.width = cfg.native_output_width;
    native_stream.height = cfg.native_output_height;

    auto &rectify_stream = impl_->stream[rectify_idx];
    rectify_stream.enabled = cfg.rectify_enable;
    rectify_stream.pym_only = false;
    rectify_stream.width = cfg.rectify_output_width;
    rectify_stream.height = cfg.rectify_output_height;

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
        int ret = camera_open(
            &impl_->cam[i].cam_fd,
            impl_->cam[i].i2c_addr,
            impl_->input_w, impl_->input_h, cfg.fps,
            cfg.line_length, cfg.frame_length,
            2400, 20, 1, cfg.eeprom_addr, cfg.tuning_file);
        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    for(std::size_t i = 0; i < eyes; i++){
        if(vin_open(&impl_->cam[i].vin, impl_->cam[i].mipi_rx,
                    impl_->input_w, impl_->input_h, cfg.fps) != 0){
            deinit();
            return Status::HwError;
        }
    }

    for(std::size_t i = 0; i < eyes; i++){
        if(isp_open(&impl_->cam[i].isp, impl_->input_w, impl_->input_h,
                    kIspHwId, impl_->cam[i].isp_slot, cfg.fps) != 0){
            deinit();
            return Status::HwError;
        }
    }

    // YNR (2D/3D denoise) sits between ISP and PYM, so both streams are
    // denoised. The main PYM must be created before any GDC on this chain.
    // YNR（2D/3D 去噪）位于 ISP 与 PYM 之间，两路流都经过去噪。主 PYM 要先于
    // 该链路上的 GDC 创建。
    for(std::size_t i = 0; i < eyes; i++){
        if(ynr_open(&impl_->cam[i].ynr, impl_->input_w, impl_->input_h,
                    kYnrHwId, impl_->cam[i].isp_slot) != 0){
            deinit();
            return Status::HwError;
        }
    }

    pym_plan_t src_plan{};
    src_plan.out_w = impl_->input_w;
    src_plan.out_h = impl_->input_h;
    src_plan.region_w = impl_->input_w;
    src_plan.region_h = impl_->input_h;
    for(std::size_t i = 0; i < eyes; i++){
        if(pym_open(&impl_->cam[i].pym1, impl_->input_w, impl_->input_h,
                    &src_plan, nullptr, kPymMainHwId, impl_->cam[i].isp_slot, 0) != 0){
            deinit();
            return Status::HwError;
        }
    }

    // Post PYM + GDC per stream and eye. The native stream skips GDC when the
    // post PYM can crop the target directly from its layer.
    // 每目每路的后级 PYM + GDC。原生流若可由后级 PYM 直接从图层裁出目标尺寸，
    // 则省掉 GDC。
    for(std::size_t i = 0; i < eyes; i++){
        auto &c = impl_->cam[i];
        if(native_stream.enabled){
            if(pym_open(&c.pym[0], impl_->input_w, impl_->input_h,
                        &native_geom.plan, nullptr,
                        kPymNativePostHwId, c.isp_slot, 1) != 0){
                deinit();
                return Status::HwError;
            }
            if(!native_geom.pym_only){
                const auto &grid = (i == static_cast<std::size_t>(CamIndex::Left)) ? native_left : native_right;
                if(gdc_open(&c.gdc[0], &c.gdc_bin[0], grid.data(),
                            native_geom.layer_w, native_geom.layer_h,
                            native_geom.width, native_geom.height) != 0){
                    deinit();
                    return Status::HwError;
                }
            }
        }
        if(rectify_stream.enabled){
            if(pym_open(&c.pym[1], impl_->input_w, impl_->input_h,
                        &rectify_geom.plan, nullptr,
                        kPymRectifyPostHwId, c.isp_slot, 1) != 0){
                deinit();
                return Status::HwError;
            }
            const auto &grid = (i == static_cast<std::size_t>(CamIndex::Left)) ? rectify_left : rectify_right;
            if(gdc_open(&c.gdc[1], &c.gdc_bin[1], grid.data(),
                        rectify_geom.layer_w, rectify_geom.layer_h,
                        rectify_geom.width, rectify_geom.height) != 0){
                deinit();
                return Status::HwError;
            }
        }
    }

    for(std::size_t i = 0; i < eyes; i++){
        auto &c = impl_->cam[i];
        if(vflow_build_main(&c.vflow_main, c.cam_fd, c.vin, c.isp, c.ynr, c.pym1) != 0){
            deinit();
            return Status::HwError;
        }
        if(native_stream.enabled &&
           vflow_build_post(&c.vflow_post[0], c.pym[0], c.gdc[0]) != 0){
            deinit();
            return Status::HwError;
        }
        if(rectify_stream.enabled &&
           vflow_build_post(&c.vflow_post[1], c.pym[1], c.gdc[1]) != 0){
            deinit();
            return Status::HwError;
        }
    }

    if(native_stream.enabled)*native_cal = native_cal_out;
    if(rectify_stream.enabled)*rectify_cal = rectify_cal_out;

    return Status::Ok;
}

void Pipeline::deinit()
{
    if(!impl_->inited)
        return;

    // Stop the bridge before touching the flows it reads from.
    // 先停桥接线程，再动它读取的 flow。
    impl_->bridge_run.store(false);
    if(impl_->bridge_started){
        if(impl_->bridge.joinable())impl_->bridge.join();
        impl_->bridge_started = false;
    }

    constexpr std::size_t eyes = static_cast<std::size_t>(CamIndex::Num);
    constexpr std::size_t streams = Impl::kStreams;

    for(std::size_t i = 0; i < eyes; i++){
        auto &c = impl_->cam[i];

        // Without a flow, close the nodes here. A flow only owns nodes already
        // added to it.
        // 尚无 flow 时在此关闭节点；flow 只接管已加入的节点。
        if(c.vflow_main == 0){
            if(c.vin)hbn_vnode_close(c.vin);
            if(c.isp)hbn_vnode_close(c.isp);
            if(c.ynr)hbn_vnode_close(c.ynr);
            if(c.pym1)hbn_vnode_close(c.pym1);
        }
        teardown_cam(c.vflow_main, c.cam_fd);

        for(std::size_t s = 0; s < streams; s++){
            if(c.vflow_post[s] == 0){
                if(c.pym[s])hbn_vnode_close(c.pym[s]);
                if(c.gdc[s])hbn_vnode_close(c.gdc[s]);
            }
            teardown_flow(c.vflow_post[s]);
            if(c.gdc_bin[s].fd != 0)
                hb_mem_free_buf(c.gdc_bin[s].fd);
            c.gdc_bin[s] = hb_mem_common_buf_t{};
            c.pym[s] = 0;
            c.gdc[s] = 0;
            c.vflow_post[s] = 0;
        }

        c.cam_fd = 0;
        c.vin = 0;
        c.isp = 0;
        c.ynr = 0;
        c.pym1 = 0;
        c.vflow_main = 0;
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

// No wall-domain mapping on this pipeline: frame stamps are raw boot-epoch
// latches and the caller must shift them (node device_stamp). RDKX5-only
// grid servo calibration is the sole source of wall-domain stamps (B1).
// 本平台无墙上映射：帧戳是裸开机纪元门闩，需调用方自行平移（节点
// device_stamp）。墙上域戳仅来自 RDKX5 网格伺服校准（B1）。
bool Pipeline::frame_stamp_wall_domain() const
{
    return false;
}

int64_t Pipeline::wall_offset_ns() const
{
    // No wall mapping on this pipeline: IMU packets stay boot-epoch exactly
    // like the frames and the node's device_stamp handles both.
    // 本平台无墙上映射：IMU 包与帧一样保持开机纪元，由节点的 device_stamp
    // 统一处理。
    return 0;
}

Status Pipeline::start(CamIndex first)
{
    if(!impl_->inited)
        return Status::ParamError;
    if(impl_->bridge_started)
        return Status::ParamError;

    const std::size_t a = static_cast<std::size_t>(first);
    const std::size_t b = static_cast<std::size_t>(
        first == CamIndex::Right ? CamIndex::Left : CamIndex::Right);
    const std::size_t native_idx = static_cast<std::size_t>(VflowType::Native);
    const std::size_t rectify_idx = static_cast<std::size_t>(VflowType::Rectify);

    for(std::size_t i : {a, b}){
        if(hbn_vflow_start(impl_->cam[i].vflow_main) != 0){
            deinit();
            return Status::HwError;
        }
    }
    for(std::size_t s : {native_idx, rectify_idx}){
        if(!impl_->stream[s].enabled)continue;
        for(std::size_t i : {a, b}){
            if(hbn_vflow_start(impl_->cam[i].vflow_post[s]) != 0){
                deinit();
                return Status::HwError;
            }
        }
    }

    impl_->bridge_run.store(true);
    try{
        impl_->bridge = std::thread(&Impl::bridge_loop, impl_.get());
        impl_->bridge_started = true;
    }catch(...){
        impl_->bridge_run.store(false);
        deinit();
        return Status::HwError;
    }
    return Status::Ok;
}

void Pipeline::stop()
{
    if(!impl_->inited)
        return;

    impl_->bridge_run.store(false);
    if(impl_->bridge_started){
        if(impl_->bridge.joinable())impl_->bridge.join();
        impl_->bridge_started = false;
    }

    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        auto &c = impl_->cam[i];
        if(c.vflow_main != 0)hbn_vflow_stop(c.vflow_main);
        for(std::size_t s = 0; s < Impl::kStreams; s++)
            if(c.vflow_post[s] != 0)hbn_vflow_stop(c.vflow_post[s]);
    }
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
    const bool native = (type == VflowType::Native);
    const bool from_pym = native && impl_->stream[s].pym_only;

    hbn_vnode_image_t img;
    hbn_vnode_image_group_t grp;
    memset(&img, 0, sizeof(img));
    memset(&grp, 0, sizeof(grp));

    if(from_pym){
        if(hbn_vnode_getframe_group(c.pym[s], 0, timeout_ms, &grp) != 0)
            return Status::Timeout;
    }else{
        if(c.gdc[s] == 0 || hbn_vnode_getframe(c.gdc[s], 0, timeout_ms, &img) != 0)
            return Status::Timeout;
    }

    const hb_mem_graphic_buf_t &buf =
        from_pym ? grp.buf_group.graph_group[0] : img.buffer;

    // Invalidate CPU cache lines before reading buffers written by hardware.
    // 读取硬件写入的缓冲区前，先使对应的 CPU 缓存行失效。
    if(buf.virt_addr[0] != nullptr)
        hb_mem_invalidate_buf_with_vaddr((uint64_t)buf.virt_addr[0], buf.size[0]);
    if(buf.plane_cnt > 1 && buf.virt_addr[1] != nullptr)
        hb_mem_invalidate_buf_with_vaddr((uint64_t)buf.virt_addr[1], buf.size[1]);

    if((uint32_t)buf.width != width || (uint32_t)buf.height != height){
        if(from_pym)hbn_vnode_releaseframe_group(c.pym[s], 0, &grp);
        else        hbn_vnode_releaseframe(c.gdc[s], 0, &img);
        return Status::ParamError;
    }

    // Without an LPWM edge, the frame cannot be paired with IMU samples. Do not substitute another clock.
    // 缺少 LPWM 触发沿就无法与 IMU 采样对齐，不能用其他时钟补时间戳。
    const int64_t trigger_value_ns = trigger_ts_ns(from_pym ? grp.info : img.info);
    const uint64_t ts_ns = frame_ts_ns(from_pym ? grp.info : img.info, impl_->timestamp_exposure_start);
    if(ts_ns == 0){
        if(from_pym)hbn_vnode_releaseframe_group(c.pym[s], 0, &grp);
        else        hbn_vnode_releaseframe(c.gdc[s], 0, &img);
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

    if(from_pym)hbn_vnode_releaseframe_group(c.pym[s], 0, &grp);
    else        hbn_vnode_releaseframe(c.gdc[s], 0, &img);
    return Status::Ok;
}

} // namespace pipeline
} // namespace dsc
