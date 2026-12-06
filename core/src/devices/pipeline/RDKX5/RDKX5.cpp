/**
 * @file RDKX5.cpp
 * @brief RDK X5 pipeline: camera probe/init, VIN-ISP-VSE/GDC flow setup, frame fetch.
 *
 * Backend of dsc::pipeline::Pipeline for the RDK X5 / Horizon driver stack, built
 * on the node helpers declared in RDKX5.h.
 *
 * Ownership: acquired handles and buffers are stored in Impl. deinit() releases them
 * whether initialization completed or failed partway through; the flow owns the nodes
 * it was given. Calibration remains caller-owned and its pointer is not retained
 * after init().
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
// SC132GS sensor identification, used to probe a candidate bus + address; the same
// register and value dsc-detect-camera reports
constexpr uint16_t kChipIdReg = 0x3107;
constexpr uint16_t kChipId    = 0x0132;

/**
 * @brief Convert the driver's LPWM trigger timestamp to nanoseconds.
 *
 * @param[in] info Frame information returned with the frame.
 * @return Trigger edge in nanoseconds on the device clock.
 */
int64_t trigger_ts_ns(const hbn_frame_info_t &info)
{
    return static_cast<int64_t>(info.trig_tv.tv_sec) * 1000000000LL +
           static_cast<int64_t>(info.trig_tv.tv_usec) * 1000LL;
}

/**
 * @brief Approximate mid-exposure from the trigger edge and frame start.
 *
 * The IMU tracker uses the trigger edge itself. There is deliberately no
 * fallback to the driver's timestamps field, so a frame without trigger
 * information reports 0 rather than a value from a different clock.
 *
 * @param[in] info Frame information returned with the frame.
 * @return Exposure midpoint in nanoseconds on the device clock, or 0 when
 *         trig_tv is unset.
 */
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

/* Fetch one frame from @p node, check the geometry and LPWM timestamp, and copy the
 * planes into caller-owned buffers. ISP, GDC and VSE all publish single images on this
 * platform, read with the plain getframe. */
Status fetch_image(hbn_vnode_handle_t node, uint32_t chn,
                   uint8_t *y, uint8_t *uv,
                   uint32_t width, uint32_t height,
                   uint32_t y_stride, uint32_t uv_stride,
                   uint64_t *timestamp_ns, uint64_t *trigger_ns,
                   uint32_t timeout_ms)
{
    hbn_vnode_image_t img;
    memset(&img, 0, sizeof(img));
    if(hbn_vnode_getframe(node, chn, timeout_ms, &img) != 0)
        return Status::Timeout;

    // Check width/height; report error on mismatch, the caller's geometry is not
    // converted or cropped here
    if((uint32_t)img.buffer.width != width || (uint32_t)img.buffer.height != height){
        hbn_vnode_releaseframe(node, chn, &img);
        return Status::ParamError;
    }

    // A frame without LPWM trigger information has no exposure instant to pair with IMU
    // samples: this is a hardware fault, reported as HwError so the capture thread stops
    // instead of delivering a timestamp from another clock.
    const uint64_t ts_ns = frame_ts_ns(img.info);
    if(ts_ns == 0){
        hbn_vnode_releaseframe(node, chn, &img);
        return Status::HwError;
    }

    // Copy row by row using each plane's stride
    for(uint32_t r = 0; r < height; ++r)
        memcpy(y + (std::size_t)r * y_stride,
               img.buffer.virt_addr[0] + (std::size_t)r * img.buffer.stride, width);
    for(uint32_t r = 0; r < height / 2; ++r)
        memcpy(uv + (std::size_t)r * uv_stride,
               img.buffer.virt_addr[1] + (std::size_t)r * img.buffer.stride, width);

    *timestamp_ns = ts_ns;
    *trigger_ns   = static_cast<uint64_t>(trigger_ts_ns(img.info));

    hbn_vnode_releaseframe(node, chn, &img);
    return Status::Ok;
}

} // namespace

struct Pipeline::Impl {
    bool probed     = false;   // both sensors answered the chip-id probe
    bool inited = false;   // stream built
    bool hb_mem_opened = false;   // hb_mem_module_open() has been called and not closed

    // Per-camera resources, passed one by one when calling the node helpers.
    // Handle 0 means "stage not present" for vflow_build(); the flow owns the nodes
    // it was given, so they are all released by the teardown of that flow.
    struct CamHw {
        camera_handle_t    cam_fd  = 0;
        hbn_vnode_handle_t vin = 0, isp = 0, vse = 0, gdc = 0;
        hbn_vflow_handle_t vflow    = 0;
        hbn_vnode_handle_t output_node = 0;
        uint32_t           output_chn  = 0;
        hbn_vnode_handle_t native_node = 0;   // ISP read point A: native frames (dual stream)
        hb_mem_common_buf_t gdc_bin{};   // GDC config binary; only allocated in GDC modes
        int  mipi_rx = -1, reset_gpio = -1, i2c_bus = -1;
        uint8_t i2c_addr = 0;   // 0 = this eye was not found during probing
    } cam[static_cast<std::size_t>(CamIndex::Num)];

    // Geometry parameters, all in pixels: input = sensor, mid = GDC output and VSE
    // input (equal to input when GDC is skipped, to output for the terminal GDC of
    // Rect), output = size handed to the caller
    uint32_t input_w = 0, input_h = 0, output_w = 0, output_h = 0;
    uint32_t mid_w = 0, mid_h = 0, vse_chn = 0;
    int install_angle = 0;   // degrees, normalized to [0, 360)
    bool dual_stream = false;   // Rect: also read the native ISP frames (read point A)
};

Pipeline::Pipeline(
    uint8_t left_addr, uint8_t right_addr,
    const uint8_t *bus_list, std::size_t bus_num)
    : impl_(std::make_unique<Impl>())
{
    // Iterate bus_list: read chip id to confirm an SC132GS on that bus + address.
    // The first bus that answers wins for each eye; the other eye keeps being probed
    // on the remaining buses.
    for(std::size_t i = 0; i < bus_num; ++i){
        const uint8_t bus = bus_list[i];

        // Right camera
        if(impl_->cam[static_cast<std::size_t>(CamIndex::Right)].i2c_addr == 0){
            base::I2cDevice dev(bus, right_addr);
            uint16_t id = 0;
            if(dev && dev.read16(kChipIdReg, &id) == Status::Ok && id == kChipId){
                impl_->cam[static_cast<std::size_t>(CamIndex::Right)].i2c_bus  = bus;
                impl_->cam[static_cast<std::size_t>(CamIndex::Right)].i2c_addr = right_addr;
            }
            dev.close();
        }
        // Left camera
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

    hb_mem_module_open();   // hold the hb_mem module for the pipeline's whole lifetime
    impl_->hb_mem_opened = true;

    // Geometry parameters. A zero size is rejected up front: aspect_roi() divides by
    // the requested width and height, so a zero would fault instead of being reported
    // as a parameter error. Everything after the hb_mem_module_open()
    // above is released by deinit() on the way out.
    if(cfg.sensor_width == 0 || cfg.sensor_height == 0 ||
       cfg.output_width == 0 || cfg.output_height == 0){
        deinit();
        return Status::ParamError;
    }

    impl_->input_w = cfg.sensor_width;
    impl_->input_h = cfg.sensor_height;
    impl_->output_w = cfg.output_width;
    impl_->output_h = cfg.output_height;

    // Raw mode hands the sensor frame through untouched: the requested output size
    // must therefore be the sensor size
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

    // Determine mipi_rx and reset_gpio; both are keyed by the bus the eye was found on
    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        const int bus = impl_->cam[i].i2c_bus;
        if(bus < 0 || bus >= 32 || cfg.bus_mipi_rx[bus] == 0xFF)return Status::ParamError;

        impl_->cam[i].mipi_rx    = cfg.bus_mipi_rx[bus];
        impl_->cam[i].reset_gpio = cfg.bus_reset_gpio[bus];
    }

    // Build the stream
    // Camera node
    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        // MIPI link parameters for this sensor (link clock, settle and MCLK), fixed
        // here: they are not part of PipelineConfig and do not depend on the geometry
        int ret = camera_open(
            &impl_->cam[i].cam_fd,
            impl_->cam[i].i2c_addr,
            impl_->input_w, impl_->input_h, cfg.fps,
            cfg.line_length, cfg.frame_length,
            1200, 20, 1, cfg.tuning_file);

        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    // VIN node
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

    // ISP node
    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        int ret = isp_open(
            &impl_->cam[i].isp,
            impl_->input_w, impl_->input_h);
        if(ret){
            deinit();
            return Status::HwError;
        }
    }

    // GDC node
    // Rect: rectify + rotation, and the terminal node of the chain;
    // Resize + install rotation: pure rotation;
    // Raw: skip GDC
    if(cfg.mode != OutputMode::Raw){
        // Resize and Rect both update output intrinsics, so both need calibration.
        if(cal == nullptr){
            deinit();
            return Status::ParamError;
        }

        // Normalize the install angle to [0, 360) degrees; only a right angle can be
        // expressed by the map rotation below
        impl_->install_angle = ((cal->install_angle % 360) + 360) % 360;
        if(impl_->install_angle % 90 != 0){
            deinit();
            return Status::ParamError;
        }

        // Rotated width/height: the map is built in the output orientation, so the
        // sensor size is swapped for 90 and 270 degrees
        const bool swap = (impl_->install_angle == 90 || impl_->install_angle == 270);
        const uint32_t src_w = swap ? impl_->input_h : impl_->input_w;
        const uint32_t src_h = swap ? impl_->input_w : impl_->input_h;

        if(cfg.mode == OutputMode::Rect){
            // The GDC is the terminal node: it rectifies and scales straight to the
            // requested output size, so the map and the grid are that size (no
            // intermediate rectification grid and no VSE stage). Rotation is applied by
            // the GDC, so the rectification is computed for the rotated orientation and
            // the source size is swapped. stereo_rectify_to() writes the virtual
            // intrinsics at the output resolution, so the calibration needs no further
            // crop/scale correction below.
            const uint32_t rect_w = impl_->output_w;
            const uint32_t rect_h = impl_->output_h;

            // Stereo distortion rectification for both cameras
            std::vector<RemapPoint> map[static_cast<std::size_t>(CamIndex::Num)];
            Status st = base::stereo_rectify_to(
                cal, src_w, src_h, rect_w, rect_h,
                &map[static_cast<std::size_t>(CamIndex::Left)],
                &map[static_cast<std::size_t>(CamIndex::Right)]);
            if(st != Status::Ok){
                deinit();
                return Status::Unsupported;
            }

            // gdc_open per camera (map[0]=Right, map[1]=Left)
            for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
                int ret = gdc_open(
                    &impl_->cam[i].gdc, &impl_->cam[i].gdc_bin,
                    map[i].data(), impl_->input_w, impl_->input_h,
                    rect_w, rect_h, impl_->install_angle);
                if(ret){
                    deinit();
                    return Status::HwError;
                }
            }

            // Terminal GDC: the rectified frame already has the requested size, the whole
            // frame is handed to the caller, and the calibration is already at that size.
            impl_->mid_w = rect_w;
            impl_->mid_h = rect_h;

            // Dual read: the native stream re-reads the ISP frames the GDC consumes.
            // No extra binding is needed for an intermediate-node read (the RDKS600
            // backend is board-verified with the same topology).
            if(impl_->dual_stream)
                for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++)
                    impl_->cam[i].native_node = impl_->cam[i].isp;
        }
        else if(impl_->install_angle != 0){
            // Rotation-only correction: identity map, so the GDC only rotates and the
            // mid size stays the source size
            impl_->mid_w = src_w;
            impl_->mid_h = src_h;

            // Generate identity Map
            std::vector<RemapPoint> map[static_cast<std::size_t>(CamIndex::Num)];
            const uint32_t n = impl_->mid_w * impl_->mid_h;
            for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
                map[i].resize(n);
                for(uint32_t p = 0; p < n; p++){
                    map[i][p].x = p % impl_->mid_w;
                    map[i][p].y = p / impl_->mid_w;
                }
            }

            // gdc_open per camera (map[0]=Right, map[1]=Left)
            for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
                int ret = gdc_open(
                    &impl_->cam[i].gdc, &impl_->cam[i].gdc_bin,
                    map[i].data(), impl_->input_w, impl_->input_h,
                    impl_->mid_w, impl_->mid_h, impl_->install_angle);
                if(ret){
                    deinit();
                    return Status::HwError;
                }
            }
        }
        // Not through GDC: mid takes the sensor size directly (VSE input)
        else{
            impl_->mid_w = impl_->input_w;
            impl_->mid_h = impl_->input_h;
        }
    }

    // VSE node (Resize only: Rect publishes the whole terminal-GDC frame above)
    if(cfg.mode == OutputMode::Resize){
        // Aspect-ratio-preserving ROI, then the VSE output channel: the down-scaling
        // channel when the ROI covers the output, the up-scaling channel when it is
        // smaller (0 = down-scaling, 5 = up-scaling on this platform)
        const common_rect_t roi = aspect_roi(impl_->mid_w, impl_->mid_h,
                                             impl_->output_w, impl_->output_h);
        impl_->vse_chn = (impl_->output_w > roi.w || impl_->output_h > roi.h) ? 5 : 0;

        // The caller chooses the output size; there is no supported-size table here.
        // aspect_roi() may round the crop by up to one pixel for an arbitrary output
        // size, which only makes the horizontal and vertical scale differ by that same
        // sub-pixel amount and is recorded by the intrinsics write-back below. Any size
        // the hardware truly cannot serve fails in vse_open(), which fails init.

        // vse_open per camera
        for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
            int ret = vse_open(
                &impl_->cam[i].vse, impl_->mid_w, impl_->mid_h,
                impl_->output_w, impl_->output_h, impl_->vse_chn);
            if(ret){
                deinit();
                return Status::HwError;
            }
        }

        // Write back intrinsics: VSE aspect crop + scale (mid coords -> output coords)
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

    // Bind each eye's nodes into its own flow and remember the node/channel to fetch
    // frames from (Raw: ISP, Resize: VSE, Rect: GDC, which rectifies+scales to the output)
    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        int ret = vflow_build(
            &impl_->cam[i].vflow, impl_->cam[i].cam_fd,
            impl_->cam[i].vin, impl_->cam[i].isp,
            impl_->cam[i].gdc, impl_->cam[i].vse,
            impl_->vse_chn,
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
    // Runs on every init() failure path, where inited is still false, so an
    // "if(!inited) return" guard would skip cleanup entirely. teardown_cam()
    // ignores zero handles.

    for(std::size_t i = 0; i < static_cast<std::size_t>(CamIndex::Num); i++){
        // teardown_cam() only releases nodes the flow owns, which is true once
        // vflow_build() has added them; before that init() has to close them.
        if(impl_->cam[i].vflow == 0){
            if(impl_->cam[i].vin)hbn_vnode_close(impl_->cam[i].vin);
            if(impl_->cam[i].isp)hbn_vnode_close(impl_->cam[i].isp);
            if(impl_->cam[i].vse)hbn_vnode_close(impl_->cam[i].vse);
            if(impl_->cam[i].gdc)hbn_vnode_close(impl_->cam[i].gdc);
        }
        teardown_cam(impl_->cam[i].vflow, impl_->cam[i].cam_fd,
                     impl_->cam[i].vin, impl_->cam[i].isp,
                     impl_->cam[i].vse, impl_->cam[i].gdc,
                     &impl_->cam[i].gdc_bin, impl_->cam[i].reset_gpio);
        // teardown passes the handles by value, so they are not written back; clear the
        // stored ones here to leave no stale handle behind
        impl_->cam[i].cam_fd = 0;
        impl_->cam[i].vin = impl_->cam[i].isp = impl_->cam[i].vse = impl_->cam[i].gdc = 0;
        impl_->cam[i].vflow = 0;
        impl_->cam[i].output_node = 0;
        impl_->cam[i].output_chn  = 0;
        impl_->cam[i].native_node = 0;
    }

    // Restore each controlled sensor to its normal, detectable state after its flow
    // has been destroyed by running the reset sequence again.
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
                           uint64_t *timestamp_ns, uint64_t *trigger_ns,
                           uint32_t timeout_ms)
{
    // y, uv, timestamp_ns and trigger_ns are caller-owned; the stream must be initialized
    if(y == nullptr || uv == nullptr || timestamp_ns == nullptr ||
       trigger_ns == nullptr || !impl_->inited)
        return Status::ParamError;

    const std::size_t i = static_cast<std::size_t>(idx);
    auto &c = impl_->cam[i];

    return fetch_image(c.output_node, c.output_chn,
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
    if(y == nullptr || uv == nullptr || timestamp_ns == nullptr ||
       trigger_ns == nullptr || !impl_->inited)
        return Status::ParamError;

    auto &c = impl_->cam[static_cast<std::size_t>(idx)];
    if(c.native_node == 0)return Status::ParamError;   // no dual-read point: init() was not asked

    /* Read point A: the ISP intermediate the terminal GDC consumes. It comes out of
     * the ISP main channel at the sensor size, non-grouped on this platform, and
     * carries the same LPWM trigger edge as the rectified stream. */
    return fetch_image(c.native_node, ISP_MAIN_FRAME,
                       y, uv, width, height, y_stride, uv_stride,
                       timestamp_ns, trigger_ns, timeout_ms);
}

} // namespace pipeline
} // namespace dsc
