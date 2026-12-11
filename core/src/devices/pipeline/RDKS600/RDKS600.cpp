/**
 * @file RDKS600.cpp
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "devices/pipeline/RDKS600/RDKS600.h"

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

// The BSP uses ISP/PYM hw_id 3 for direct sensors, 0 for GMSL.
// BSP 为直连传感器分配 ISP/PYM hw_id 3，为 GMSL 传感器分配 0。
constexpr uint32_t kIspHwId = 3;
constexpr uint32_t kPymHwId = 3;

// Start at slot 4 (BSP isp0_next_slot_id); starting at 0 left the nodes unbound.
// 从槽位 4（BSP 的 isp0_next_slot_id 起始值）分配；从 0 开始会导致节点绑定不上。
constexpr uint32_t kIspSlotBase = 4;

/** Convert the driver's LPWM trigger timestamp (rising edge) to nanoseconds. */
int64_t trigger_ts_ns(const hbn_frame_info_t &info)
{
    return static_cast<int64_t>(info.trig_tv.tv_sec) * 1000000000LL +
           static_cast<int64_t>(info.trig_tv.tv_usec) * 1000LL;
}

/** Estimate the exposure midpoint from the trigger and frame-start times; the
 *  IMU tracker uses the trigger edge itself.  Trigger and frame start come from
 *  the same hardware clock, so the midpoint follows each eye's auto exposure.
 *  There is deliberately no fallback to any other timestamp, so a frame without
 *  trigger information reports 0. */
uint64_t frame_ts_ns(const hbn_frame_info_t &info)
{
    const int64_t trigger_ns = trigger_ts_ns(info);
    const int64_t frame_start_ns =
        static_cast<int64_t>(info.tv.tv_sec) * 1000000000LL +
        static_cast<int64_t>(info.tv.tv_usec) * 1000LL;
    if(trigger_ns <= 0 || frame_start_ns <= trigger_ns)
        return static_cast<uint64_t>(trigger_ns > 0 ? trigger_ns : 0);
    return static_cast<uint64_t>(trigger_ns + (frame_start_ns - trigger_ns) / 2);
}

/* Fetch one image from @p node, check the geometry and LPWM timestamp, and copy the
 * planes into caller-owned buffers. ISP and PYM publish frame groups on S600: PYM
 * groups its pyramid slots, while the platform also marks direct ISP output as
 * stream_group=1. Asking either grouped producer for a single image starts the flow
 * but never returns a frame; the requested image is entry @p chn in the group. GDC
 * publishes one image, read with the plain getframe. */
Status fetch_image(hbn_vnode_handle_t node, uint32_t chn, bool grouped,
                   uint8_t *y, uint8_t *uv,
                   uint32_t width, uint32_t height,
                   uint32_t y_stride, uint32_t uv_stride,
                   uint64_t *timestamp_ns, uint64_t *trigger_ns,
                   uint32_t timeout_ms)
{
    hbn_vnode_image_t img;
    hbn_vnode_image_group_t grp;
    memset(&img, 0, sizeof(img));
    memset(&grp, 0, sizeof(grp));

    if(grouped){
        if(hbn_vnode_getframe_group(node, chn, timeout_ms, &grp) != 0)
            return Status::Timeout;
    }
    else if(hbn_vnode_getframe(node, chn, timeout_ms, &img) != 0){
        return Status::Timeout;
    }

    const hb_mem_graphic_buf_t &buf =
        grouped ? grp.buf_group.graph_group[chn] : img.buffer;

    // The node's buffers are allocated CACHED and written by the hardware, so the CPU's
    // view has to be invalidated before the planes below are read; otherwise a read can
    // hit a stale cache line. The platform's capture path does the same immediately
    // after hbn_vnode_getframe (hobot_mipi_cam, src/s100/hobot_mipi_cap_iml.cpp).
    if(buf.virt_addr[0] != nullptr)
        hb_mem_invalidate_buf_with_vaddr((uint64_t)buf.virt_addr[0], buf.size[0]);
    if(buf.plane_cnt > 1 && buf.virt_addr[1] != nullptr)
        hb_mem_invalidate_buf_with_vaddr((uint64_t)buf.virt_addr[1], buf.size[1]);

    // Check width/height; report error on mismatch, the caller's geometry is not
    // converted or cropped here
    if((uint32_t)buf.width != width || (uint32_t)buf.height != height){
        if(grouped)hbn_vnode_releaseframe_group(node, chn, &grp);
        else       hbn_vnode_releaseframe(node, chn, &img);
        return Status::ParamError;
    }

    // A frame without LPWM trigger information has no exposure instant to pair with IMU
    // samples: this is a hardware fault, reported as HwError so the capture thread stops
    // instead of delivering a timestamp from another clock.
    const uint64_t ts_ns = frame_ts_ns(grouped ? grp.info : img.info);
    if(ts_ns == 0){
        if(grouped)hbn_vnode_releaseframe_group(node, chn, &grp);
        else       hbn_vnode_releaseframe(node, chn, &img);
        return Status::HwError;
    }

    // Copy row by row using each plane's stride. A captured RAW10 frame is a single
    // packed plane (the capture node reports plane_cnt 1 and leaves virt_addr[1] null),
    // so the second plane is only copied when the node actually produced one.
    for(uint32_t r = 0; r < height; ++r)
        memcpy(y + (std::size_t)r * y_stride,
               buf.virt_addr[0] + (std::size_t)r * buf.stride, width);
    if(buf.plane_cnt > 1 && buf.virt_addr[1] != nullptr)
        for(uint32_t r = 0; r < height / 2; ++r)
            memcpy(uv + (std::size_t)r * uv_stride,
                   buf.virt_addr[1] + (std::size_t)r * buf.stride, width);

    *timestamp_ns = ts_ns;
    const int64_t trigger_value_ns = trigger_ts_ns(grouped ? grp.info : img.info);
    *trigger_ns = static_cast<uint64_t>(trigger_value_ns > 0 ? trigger_value_ns : 0);

    if(grouped)hbn_vnode_releaseframe_group(node, chn, &grp);
    else       hbn_vnode_releaseframe(node, chn, &img);
    return Status::Ok;
}


} // namespace

struct Pipeline::Impl {
    bool probed     = false;
    bool inited = false;
    bool hb_mem_opened = false;

    struct CamHw {
        camera_handle_t    cam_fd  = 0;
        hbn_vnode_handle_t vin = 0, isp = 0, pym = 0, gdc = 0, ynr = 0;
        hbn_vflow_handle_t vflow    = 0;
        hbn_vnode_handle_t output_node = 0;
        uint32_t           output_chn  = 0;
        hbn_vnode_handle_t native_node = 0;   // ISP read point A: native frames (dual stream)
        uint32_t           isp_slot    = 0;   // ISP slot, reused as the PYM slot
        hb_mem_common_buf_t gdc_bin{};   // GDC config binary; only allocated in GDC modes
        int  mipi_rx = -1, reset_gpio = -1, i2c_bus = -1;
        uint8_t i2c_addr = 0;
    } cam[static_cast<std::size_t>(CamIndex::Num)];

    // output_roi is in PYM input coordinates; it is used to update the intrinsics.
    // output_roi 以 PYM 输入帧为基准，用于更新内参。
    uint32_t input_w = 0, input_h = 0, output_w = 0, output_h = 0;
    uint32_t mid_w = 0, mid_h = 0;
    uint32_t pym_in_w = 0, pym_in_h = 0;
    dsc_rect_t output_roi{};
    int install_angle = 0;   // degrees, normalized to [0, 360)
    bool dual_stream = false;   // Rect: also read the native ISP frames (read point A)
    uint32_t native_downscale = 1;   // Rect + dual: hardware factor of the native stream
    bool ynr_enable = false;         // Insert the YNR node on the ISP online stream (ch1)
    bool ynr_2d_en = false;
    bool ynr_3d_en = false;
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

Status Pipeline::init(const PipelineConfig &cfg, StereoImuModel *cal)
{
    if(!impl_->probed)return Status::NotFound;
    if(impl_->inited)return Status::ParamError;

    hb_mem_module_open();
    impl_->hb_mem_opened = true;

    // Reject zero dimensions before the ROI calculations, which divide by the output dimensions.
    // ROI 计算会除以输出宽高，因此先拒绝尺寸为 0 的配置。
    if(cfg.sensor_width == 0 || cfg.sensor_height == 0 ||
       cfg.output_width == 0 || cfg.output_height == 0){
        deinit();
        return Status::ParamError;
    }

    impl_->input_w = cfg.sensor_width;
    impl_->input_h = cfg.sensor_height;
    impl_->output_w = cfg.output_width;
    impl_->output_h = cfg.output_height;

    // Raw uses ISP NV12 output at sensor size, without scaling or rectification.
    // Raw 直接取传感器尺寸的 ISP NV12 输出，不缩放、不校正。
    if(cfg.mode == OutputMode::Raw)
        if(cfg.sensor_width != cfg.output_width || cfg.sensor_height != cfg.output_height){
            deinit();
            return Status::ParamError;
        }

    // The native second stream is the Rect chain's ISP read, so only Rect supports it
    if(cfg.dual_stream && cfg.mode != OutputMode::Rect){
        deinit();
        return Status::Unsupported;
    }
    impl_->dual_stream = cfg.dual_stream;
    impl_->native_downscale = cfg.native_downscale > 1 ? cfg.native_downscale : 1;
    if(impl_->native_downscale != 1 && !impl_->dual_stream){
        deinit();
        return Status::ParamError;
    }

    // YNR consumes the ISP online stream (ch1) and feeds PYM; Raw reads the ISP
    // ch0 offline YUV420 directly and has no PYM, so the two cannot share a flow.
    // YNR 走 ISP 在线流（ch1）并喂给 PYM；Raw 直接读 ISP ch0 离线 YUV420 且无 PYM，
    // 两者不可共存。
    impl_->ynr_enable = cfg.ynr_enable;
    impl_->ynr_2d_en  = cfg.ynr_2d_en;
    impl_->ynr_3d_en  = cfg.ynr_3d_en;
    if(impl_->ynr_enable && cfg.mode == OutputMode::Raw){
        deinit();
        return Status::Unsupported;
    }

    // Determine mipi_rx and reset_gpio; both are keyed by the bus the eye was found on.
    // The same pass fixes each eye's node slot, so the two eyes cannot share one.
    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        const int bus = impl_->cam[i].i2c_bus;
        if(bus < 0 || bus >= 32 || cfg.bus_mipi_rx[bus] == 0xFF){
            deinit();
            return Status::ParamError;
        }

        impl_->cam[i].mipi_rx    = cfg.bus_mipi_rx[bus];
        impl_->cam[i].reset_gpio = cfg.bus_reset_gpio[bus];
        impl_->cam[i].isp_slot   = kIspSlotBase + static_cast<uint32_t>(i);
    }

    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        // Use the S600 dual-sensor preset for MIPI timing; X5 uses a link clock of 1200.
        // MIPI 时序沿用 S600 双目配置；X5 的链路时钟为 1200。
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

    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        int ret = vin_open(
            &impl_->cam[i].vin,
            impl_->cam[i].mipi_rx,
            impl_->input_w, impl_->input_h, cfg.fps);
        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        int ret = isp_open(
            &impl_->cam[i].isp,
            impl_->input_w, impl_->input_h,
            kIspHwId, impl_->cam[i].isp_slot, cfg.fps, impl_->ynr_enable);
        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    // YNR hangs off the ISP ch1 online stream and reuses the ISP hardware id and
    // slot. It must exist before vflow_build() binds it into the flow.
    // YNR 挂在 ISP ch1 在线流上，硬件号和槽位与所挂 ISP 一致；必须在 vflow_build()
    // 之前创建。
    if(impl_->ynr_enable){
        for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
            int ret = ynr_open(
                &impl_->cam[i].ynr,
                impl_->input_w, impl_->input_h,
                kIspHwId, impl_->cam[i].isp_slot,
                impl_->ynr_2d_en, impl_->ynr_3d_en);
            if(ret){
                deinit();
                return Status::HwError;
            }
        }
    }

    // PYM reads pym_in_* and writes mid_*; output_roi is the crop the intrinsics
    // correction below assumes. For Rect the GDC runs first and resamples straight onto
    // the requested output (terminal GDC), so PYM is not opened and pym_in/mid/output_roi
    // are only filled for coherence there.
    impl_->pym_in_w = impl_->input_w;
    impl_->pym_in_h = impl_->input_h;

    // Rect + dual stream with a hardware factor: a PYM stage runs before the terminal
    // GDC, so the GDC rectifies the half-size ISP frame and the native read point is
    // the PYM output rather than the ISP.
    const bool hw_native =
        cfg.mode == OutputMode::Rect && impl_->dual_stream && impl_->native_downscale > 1;
    if(hw_native && (impl_->input_w % 2 != 0 || impl_->input_h % 2 != 0)){
        deinit();
        return Status::Unsupported;
    }

    if(cfg.mode == OutputMode::Raw){
        impl_->mid_w = impl_->input_w;
        impl_->mid_h = impl_->input_h;
    }
    else{
        if(cal == nullptr)return Status::ParamError;

        impl_->install_angle = ((cal->install_angle % 360) + 360) % 360;
        if(impl_->install_angle % 90 != 0) return Status::ParamError;

        // Build maps in the installed orientation: 90° and 270° swap the axes.
        // 映射按安装朝向生成；90° 和 270° 时交换宽高。
        const bool swap = (impl_->install_angle == 90 || impl_->install_angle == 270);

        if(cfg.mode == OutputMode::Rect){
            // The GDC is the terminal node: it rectifies and scales straight to the
            // requested output size. Without a hardware native stream it samples the ISP
            // frame at sensor size; with one, the PYM stage has already halved it and the
            // GDC samples that.
            const uint32_t rect_w = impl_->output_w;
            const uint32_t rect_h = impl_->output_h;
            const uint32_t gdc_in_w = hw_native ? impl_->input_w / 2 : impl_->input_w;
            const uint32_t gdc_in_h = hw_native ? impl_->input_h / 2 : impl_->input_h;

            const uint32_t src_w = swap ? gdc_in_h : gdc_in_w;
            const uint32_t src_h = swap ? gdc_in_w : gdc_in_h;

            // stereo_rectify_to() reads the calibration at the source resolution. The
            // snapshot handed here is at sensor size, so bring it down to the frame the
            // GDC actually samples before generating the map. It writes the virtual
            // intrinsics back at the output resolution either way.
            if(hw_native){
                const double scale = 1.0 / static_cast<double>(impl_->native_downscale);
                for(CameraIntrinsics *k : {&cal->cam_left, &cal->cam_right}){
                    k->fx *= scale; k->fy *= scale;
                    k->cx *= scale; k->cy *= scale;
                    k->K[0] = k->fx; k->K[2] = k->cx;
                    k->K[4] = k->fy; k->K[5] = k->cy;
                }
            }

            std::vector<RemapPoint> map[static_cast<std::size_t>(CamIndex::Num)];
            Status st = base::stereo_rectify_to(
                cal, src_w, src_h, rect_w, rect_h,
                &map[static_cast<std::size_t>(CamIndex::Left)],
                &map[static_cast<std::size_t>(CamIndex::Right)]);
            if(st != Status::Ok){
                deinit();
                return Status::Unsupported;
            }

            for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
                int ret = gdc_open(
                    &impl_->cam[i].gdc, &impl_->cam[i].gdc_bin,
                    map[i].data(), gdc_in_w, gdc_in_h,
                    rect_w, rect_h, impl_->install_angle);
                if(ret){
                    deinit();
                    return Status::HwError;
                }
            }

            // Terminal GDC: the rectified frame already has the requested size, the whole
            // frame is handed to the caller, and the calibration is already at that size.
            impl_->pym_in_w = impl_->input_w;
            impl_->pym_in_h = impl_->input_h;
            impl_->mid_w    = gdc_in_w;
            impl_->mid_h    = gdc_in_h;
            impl_->output_roi = dsc_rect_t{0, 0, rect_w, rect_h};

            // Dual read: without a hardware factor the native stream re-reads the ISP
            // frames the GDC consumes (board-verified intermediate read, prototype probe 3).
            // With one, it reads the PYM stage that feeds the GDC; that handle is only
            // valid after pym_open() below, so it is recorded there. YNR forces the ISP
            // online (no DDR landing), so the native read point is the PYM as well.
            if(impl_->dual_stream && !hw_native && !impl_->ynr_enable)
                for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++)
                    impl_->cam[i].native_node = impl_->cam[i].isp;
        }
        else if(impl_->install_angle != 0){
            impl_->mid_w = swap ? impl_->output_h : impl_->output_w;
            impl_->mid_h = swap ? impl_->output_w : impl_->output_h;

            // Use an identity map for rotation without rectification.
            // 用恒等映射只做旋转，不做校正。
            std::vector<RemapPoint> map[static_cast<std::size_t>(CamIndex::Num)];
            const uint32_t n = impl_->output_w * impl_->output_h;
            for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
                map[i].resize(n);
                for(uint32_t p = 0; p < n; p++){
                    map[i][p].x = p % impl_->output_w;
                    map[i][p].y = p / impl_->output_w;
                }
            }

            for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
                int ret = gdc_open(
                    &impl_->cam[i].gdc, &impl_->cam[i].gdc_bin,
                    map[i].data(), impl_->mid_w, impl_->mid_h,
                    impl_->output_w, impl_->output_h, impl_->install_angle);
                if(ret){
                    deinit();
                    return Status::HwError;
                }
            }
        }
        else{
            impl_->mid_w = impl_->output_w;
            impl_->mid_h = impl_->output_h;
        }

        // Rect publishes the whole terminal-GDC frame above; Resize crops the sensor frame
        // PYM is given.
        if(cfg.mode != OutputMode::Rect)
            impl_->output_roi = aspect_roi(impl_->input_w, impl_->input_h,
                                           impl_->mid_w, impl_->mid_h);
    }

    // PYM node: reads pym_in_w x pym_in_h and writes mid_w x mid_h. Rect has no PYM stage:
    // the GDC is the terminal node and already rectified+scaled to the output, with the
    // calibration written at that resolution by stereo_rectify_to().
    // PYM node: Resize scales the sensor frame to the requested output; Rect with a
    // hardware native factor only halves it, since the GDC does the rectified resize.
    if(cfg.mode == OutputMode::Resize || hw_native || impl_->ynr_enable){
        // pym_open per camera. The caller chooses the output size; there is no supported-
        // size table here. aspect_roi() may round the crop by up to one pixel for an
        // arbitrary output size, which only makes the horizontal and vertical scale differ
        // by that same sub-pixel amount and is recorded by the intrinsics write-back below.
        // Any size the hardware truly cannot serve fails in pym_open(), which fails init.
        for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
            int ret = pym_open(
                &impl_->cam[i].pym, impl_->pym_in_w, impl_->pym_in_h,
                impl_->mid_w, impl_->mid_h,
                kPymHwId, impl_->cam[i].isp_slot, impl_->ynr_enable);
            if(ret){
                deinit();
                return Status::HwError;
            }
            // Hardware native stream, or YNR (which forces the ISP online and leaves the
            // PYM as the only DDR-backed read point): the PYM output is the read point, and
            // only now is the handle valid.
            if((hw_native || impl_->ynr_enable) && impl_->dual_stream)
                impl_->cam[i].native_node = impl_->cam[i].pym;
        }

        // Rect's PYM is an exact power-of-two step: the GDC intrinsics and map were
        // built for mid_* already, so only Resize needs the ROI-based write-back here.
        if(cfg.mode == OutputMode::Resize){
            const dsc_rect_t roi = impl_->output_roi;
            const double sfx = static_cast<double>(impl_->output_w) / roi.w;
            const double sfy = static_cast<double>(impl_->output_h) / roi.h;
            for(CameraIntrinsics *k : {&cal->cam_left, &cal->cam_right}){
                k->fx = k->fx * sfx;
                k->fy = k->fy * sfy;
                k->cx = (k->cx - roi.x) * sfx;
                k->cy = (k->cy - roi.y) * sfy;
                k->K[0] = k->fx; k->K[2] = k->cx;
                k->K[4] = k->fy; k->K[5] = k->cy;
            }
        }
    }

    // Bind each eye's nodes into its own flow and remember the node/channel to fetch frames
    // from (Raw: ISP, Resize: PYM, Rect: GDC, which rectifies+scales to the output)
    // Rect normally rectifies straight from the ISP (GDC first). With a hardware native
    // stream, or with YNR (which is online-only and must feed a PYM before the offline
    // GDC), the PYM comes first; Resize never has a GDC before PYM.
    const int gdc_before_pym =
        (cfg.mode == OutputMode::Rect && !hw_native && !impl_->ynr_enable) ? 1 : 0;
    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        int ret = vflow_build(
            &impl_->cam[i].vflow, impl_->cam[i].cam_fd,
            impl_->cam[i].vin, impl_->cam[i].isp,
            impl_->cam[i].gdc, impl_->cam[i].pym,
            impl_->cam[i].ynr,
            0, gdc_before_pym,
            &impl_->cam[i].output_node, &impl_->cam[i].output_chn);
        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    impl_->inited = true;
    return Status::Ok;
}

void Pipeline::deinit()
{
    // Partial init can leave live handles even when inited is false.
    // 初始化未完成时，即使 inited 为 false，也可能已有有效句柄。

    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        // Without a flow, close the nodes here. A flow only owns nodes already added to it.
        // 尚无 flow 时在此关闭节点。flow 只接管已加入的节点。
        if(impl_->cam[i].vflow == 0){
            if(impl_->cam[i].vin)hbn_vnode_close(impl_->cam[i].vin);
            if(impl_->cam[i].isp)hbn_vnode_close(impl_->cam[i].isp);
            if(impl_->cam[i].ynr)hbn_vnode_close(impl_->cam[i].ynr);
            if(impl_->cam[i].pym)hbn_vnode_close(impl_->cam[i].pym);
            if(impl_->cam[i].gdc)hbn_vnode_close(impl_->cam[i].gdc);
        }
        teardown_cam(impl_->cam[i].vflow, impl_->cam[i].cam_fd,
                     impl_->cam[i].vin, impl_->cam[i].isp,
                     impl_->cam[i].pym, impl_->cam[i].gdc,
                     &impl_->cam[i].gdc_bin, impl_->cam[i].reset_gpio);
        impl_->cam[i].cam_fd = 0;
        impl_->cam[i].vin = impl_->cam[i].isp = impl_->cam[i].ynr = impl_->cam[i].pym = impl_->cam[i].gdc = 0;
        impl_->cam[i].vflow = 0;
        impl_->cam[i].output_node = 0;
        impl_->cam[i].output_chn  = 0;
        impl_->cam[i].native_node = 0;
    }

    // Reset after teardown so the sensors can be probed again.
    // 销毁采集流后复位传感器，使其可以再次被探测。
    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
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

Status Pipeline::get_frame(CamIndex idx,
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

    auto &c = impl_->cam[static_cast<std::size_t>(idx)];
    /* The rectified output: GDC, or the PYM/ISP read of the other modes. */
    return fetch_image(c.output_node, c.output_chn,
                       c.output_node == c.pym || c.output_node == c.isp,
                       y, uv, width, height, y_stride, uv_stride,
                       timestamp_ns, trigger_ns, timeout_ms);
}

Status Pipeline::get_native_frame(CamIndex idx,
                                  uint8_t *y, uint8_t *uv,
                                  uint32_t width, uint32_t height,
                                  uint32_t y_stride, uint32_t uv_stride,
                                  uint64_t *timestamp_ns, uint64_t *trigger_ns,
                                  uint32_t timeout_ms)
{
    auto &c = impl_->cam[static_cast<std::size_t>(idx)];
    if(y == nullptr || uv == nullptr || timestamp_ns == nullptr ||
       trigger_ns == nullptr || !impl_->inited)
        return Status::ParamError;

    if(c.native_node == 0)return Status::ParamError;   // no dual-read point: init() was not asked

    /* Read point A: without a hardware factor this is the ISP intermediate the GDC
     * consumes; with one it is the PYM output feeding the GDC. Both publish frame
     * groups, so the grouped getter is mandatory here too. */
    return fetch_image(c.native_node, 0, /*grouped*/ true,
                       y, uv, width, height, y_stride, uv_stride,
                       timestamp_ns, trigger_ns, timeout_ms);
}

} // namespace pipeline
} // namespace dsc
