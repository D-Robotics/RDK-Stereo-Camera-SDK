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
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <time.h>
#include <unistd.h>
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
// With exposure_start, publish the trigger edge (exposure start) as the timestamp.
// 用触发沿与帧起点估算曝光中点；无法估算时退回触发时间。
// exposure_start 为真时直接以触发沿（曝光起点）作为时间戳。
uint64_t frame_ts_ns(const hbn_frame_info_t &info, bool exposure_start)
{
    const int64_t trigger_ns = trigger_ts_ns(info);
    if(exposure_start)return static_cast<uint64_t>(trigger_ns > 0 ? trigger_ns : 0);
    const int64_t frame_start_ns = static_cast<int64_t>(info.tv.tv_sec) * 1000000000LL +
                                   static_cast<int64_t>(info.tv.tv_usec) * 1000LL;
    if(trigger_ns <= 0 || frame_start_ns <= trigger_ns)return static_cast<uint64_t>(trigger_ns > 0 ? trigger_ns : 0);
    return static_cast<uint64_t>(trigger_ns + (frame_start_ns - trigger_ns) / 2);
}

}

struct Pipeline::Impl {
    bool probed = false;
    bool inited = false;

    static constexpr std::size_t kStreams = static_cast<std::size_t>(VflowType::Num);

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
    bool timestamp_exposure_start = false;
    bool latch_debug = false;  // DSC_FRAME_LATCH_DEBUG: print raw trig/tv latches per frame. 环境变量开关：逐帧打印 trig/tv 门闩原始值。
    // Wall-epoch shift added to every published image timestamp: the frame
    // latches (trig_tv/tv) live in the boot-epoch domain while consumers want
    // the phc2sys-disciplined system clock. Sampled on the live open, and
    // replaced by the servo's anchor-pair calibration when it runs.
    // 图像戳的墙上纪元平移：门闩（trig_tv/tv）在开机纪元域，消费端要的是被
    // phc2sys 纪律的系统时钟域。在生效的开流上采样；伺服运行时被其锚点对
    // 校准值替换。
    int64_t wall_offset_ns = 0;
    // True only when wall_offset_ns came from the servo's anchor-pair
    // calibration (exact boot-epoch -> wall mapping); the REALTIME-MONOTONIC
    // fallback cannot remove the boot-variable whole-second latch-epoch gap,
    // so its shift must NOT be advertised as a wall-domain stamp.
    // 仅当 wall_offset_ns 来自伺服锚点对校准（精确的开机纪元→墙上映射）时为
    // 真；REALTIME-MONOTONIC 兜底除不掉开机可变的整秒门闩纪元差，其平移
    // 不能宣告为墙上域戳。
    bool wall_domain_valid = false;
    // Set once the first live frame re-anchored the fallback shift
    // (grid_lock=false): the REALTIME-MONOTONIC sample can sit whole seconds
    // away from the latch epoch, so the fallback is calibrated on the latch
    // itself instead. The servo's anchor-pair value always supersedes it.
    // 首个活帧重锚兜底平移（grid_lock=false）后置位：REALTIME-MONOTONIC 采样
    // 可能与门闩纪元差整秒，故兜底改在门闩本身上校准。伺服的锚点对值总是
    // 覆盖它。
    bool wall_fallback_calibrated = false;

    struct Stream {
        bool     enabled = false;
        uint32_t width = 0;
        uint32_t height = 0;
    };
    Stream stream[kStreams] = {};

    // Pristine per-stream calibration, snapshotted once at the entry of init().
    // stereo_rectify/stereo_resize edit their working copy and write the edited
    // model back through the caller's pointer for camera_info publication; the
    // grid-lock servo re-opens the pipeline and must NOT feed that edited model
    // (pinhole, zero distortion, re-scaled) into another rectification pass --
    // it turned the rectify grid into an identity and published a near-native
    // image after every reopen.
    // 每个流的原始标定，在 init() 入口一次性快照。stereo_rectify/stereo_resize
    // 会改写工作副本并把改写后的模型经调用方指针回写（供 camera_info 发布）；
    // 网格伺服的流水线重开绝不能把改写后的模型（针孔、零畸变、已缩放）再喂给
    // 下一次矫正——那会使 rectify 网格退化为恒等，每次重开后发布近似 native 的图。
    StereoImuModel cal_input[kStreams] = {};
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

    // Snapshot the pristine source models once per init(): every servo reopen
    // re-runs the rectification over THIS calibration, never over the edited
    // model that stereo_rectify/stereo_resize write back through native_cal /
    // rectify_cal for camera_info publication.
    // 每次 init() 只快照一次原始模型：伺服每次重开都在这份标定上重新矫正，
    // 绝不在 stereo_rectify/stereo_resize 经 native_cal / rectify_cal 回写
    // 发布过的改写模型上再算。
    if(native_cal)impl_->cal_input[static_cast<std::size_t>(VflowType::Native)] = *native_cal;
    if(rectify_cal)impl_->cal_input[static_cast<std::size_t>(VflowType::Rectify)] = *rectify_cal;

    /* P0/C2: wrap the open pass in a lambda so the in-process phase servo can run
       it up to six times: measure the exposure-start phase -> calibrate the
       per-boot anchor latency L -> re-open, until the phase lands on the PTP
       100 ms grid target.
       P0/C2：把开流过程包成闭包，进程内相位伺服可连跑最多六次
       （测曝光起点相位 → 校准本机锚延迟 L → 重开）直至落到 PTP 100ms 网格目标。 */
    auto init_pass = [this, install_angle](const PipelineConfig &cfg,
                                           StereoImuModel *native_cal,
                                           StereoImuModel *rectify_cal,
                                           int64_t grid_phase_us,
                                           int64_t grid_latency_us) -> Status
    {
    constexpr std::size_t eyes = static_cast<std::size_t>(CamIndex::Num);

    // Open the hbmem memory management module
    // 打开 hbmem 内存管理模块
    hb_mem_module_open();
    impl_->inited = true;

    impl_->input_w = cfg.sensor_width;
    impl_->input_h = cfg.sensor_height;
    impl_->timestamp_exposure_start = cfg.timestamp_exposure_start;
    impl_->latch_debug = std::getenv("DSC_FRAME_LATCH_DEBUG") != nullptr;
    // Each pass starts from an uncalibrated shift: the pass-end sample (fallback
    // mask) or the servo's anchor-pair calibration sets the live value.
    // 每次开流都从未校准平移起步：由本开流末的采样（兜底掩模）或伺服的锚点对
    // 校准写入生效值。
    impl_->wall_offset_ns = 0;
    impl_->wall_domain_valid = false;
    impl_->wall_fallback_calibrated = false;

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
            impl_->input_w, impl_->input_h, cfg.fps, kVinOutputChannel,
            grid_phase_us, grid_latency_us);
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
        StereoImuModel cal = impl_->cal_input[static_cast<std::size_t>(VflowType::Native)];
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
        StereoImuModel cal = impl_->cal_input[static_cast<std::size_t>(VflowType::Rectify)];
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

    /* Sample the wall-epoch shift CLOCK_REALTIME - CLOCK_MONOTONIC while this
       open is live: frame latches are boot-epoch values, and get_frame()
       publishes ts + this shift so image stamps land directly on the PTP
       (phc2sys-disciplined) wall. Each servo reopen re-samples, so the
       converged open's value is the one the node sees later.
       每个生效开流都采样墙上纪元平移 REALTIME - MONOTONIC：帧门闩是开机纪元值，
       get_frame() 发布 ts + 此平移，使图像戳直接落在 PTP（phc2sys 纪律）墙上。
       每次伺服重开都重采样，最后收敛那一开的值即节点后续所用。 */
    struct timespec wall_ts, mono_ts;
    clock_gettime(CLOCK_REALTIME, &wall_ts);
    clock_gettime(CLOCK_MONOTONIC, &mono_ts);
    impl_->wall_offset_ns =
        static_cast<int64_t>(wall_ts.tv_sec - mono_ts.tv_sec) * 1000000000LL +
        (static_cast<int64_t>(wall_ts.tv_nsec) - mono_ts.tv_nsec);

    return Status::Ok;
    };

    Status st = init_pass(cfg, native_cal, rectify_cal, cfg.grid_phase_us, cfg.grid_latency_us);
    if(st != Status::Ok || !cfg.grid_lock)
        return st;

    /* P0/C2 phase servo: measure the first frame's exposure-start phase and
       re-open with a recalibrated anchor latency L = (phi - sm - adj) mod 100 ms
       until the phase lands on the target (|residual| <= 0.5 ms). The first open
       uses the configured seed latency (-1 = auto: measure the legacy-centered
       open); the in-process warm re-open latches ~5.6 ms earlier than a cold
       open, so one recalibration usually lands home (board-measured 5-142 us).
       The converged open stays initialized for the node to start later.
       P0/C2 相位伺服：测首帧曝光起点相位，按 L = (φ − sm − adj) mod 100ms
       重校准锚延迟后重开，直至相位落靶（|残差| ≤ 500µs，配合 +250µs 目标
       使曝光起点恒落 100ms 格点之后、贴近雷达首点 +246µs 均值）。首次
       开流用配置的延迟初值（−1=自动：对原居中开流测量）；进程内温再开
       比冷开锁存早 ~5.6ms，板端实测残差带 5–142µs（旧 0.6ms 判据下提前
       停）。判据取 500µs 而非原 50µs：C1 已裁决驱动拒绝一切运行时相位
       改写、逐开流重抽无法原位修正，50µs 纯靠抽签（E0 实测量 2/10 会话
       耗尽 6 次仍 >50µs → 会话误差达 0.3–0.8ms）；500µs 配合雷达格内
       ±250µs 抖动把任何会话的图-雷达戳差封顶 ~0.75ms（目标 <1ms），且
       所有已观测开流链在 6 轮内必中。收敛后的开流保持已初始化状态，由
       节点后续 start。 */
    const bool use_native = cfg.native_enable;
    const uint32_t mw = use_native ? cfg.native_output_width  : cfg.rectify_output_width;
    const uint32_t mh = use_native ? cfg.native_output_height : cfg.rectify_output_height;
    std::vector<uint8_t> my(static_cast<std::size_t>(mw) * mh);
    std::vector<uint8_t> muv(static_cast<std::size_t>(mw) * mh / 2U);

    constexpr long long kGridUs = 100000LL;
    /* Acceptance bar for the landing phase. C1 (pps_r0, R1/R3) proved the
       closed-source vin driver rejects every runtime LPWM rewrite (dynamic
       ex-attr, static mid-stream and static after stop all -10) and the
       trigger anchor latches once at open: the per-reopen draw can NOT be
       corrected in-place -- a same-open nudge attempt on the live handle is
       rejected by the driver (E0-fix, 2026-12-28). The bar is therefore the
       minimum per-session resid that still meets the sync goal: with the
       lidar's within-slot stamp wobble of +-250 us, |resid| <= 500 us bounds
       every session's img-lidar delta to ~0.75 ms max (goal: < 1 ms). A draw
       inside +-500 us lands with ~27% chance per attempt (52 draws observed
       across E0/fix/acc500 matrices), so the attempt cap -- not this bar --
       sets the residual risk of a >1 ms session (50 us demanded luck of the
       draw; 500 us is hit in a few attempts almost always).
       收敛判据。C1（pps_r0，R1/R3）实证闭源 vin 驱动拒绝一切运行时 LPWM 改写
       （动态 ex-attr、静态流中、静态停流后全部 -10），触发锚点仅在 open 时
       一次性锁存：逐开流重抽无法原位修正——同开流微调在活句柄上被驱动拒绝
       （E0-fix，2026-12-28）。故此判据取满足同步目标的最小会话残差：雷达
       格内戳抖动 ±250µs，|残差| ≤ 500µs 即把任何会话的图-雷达戳差封顶在
       ~0.75ms（目标 <1ms）。±500µs 内的签每轮约 27% 概率出现（E0/fix/acc500
       三矩阵共 52 签观测），>1ms 会话的残余风险由轮次上限（而非本判据）
       决定（50µs 靠运气，500µs 几乎总在数轮内被签中）。 */
    constexpr long long kConvergeUs = 500LL;
    /* Measured per-open latency L can class-flip on every reopen (cold ~46.7 ms
       -> transitional ~45.3 ms -> warm fixed point ~41.4 ms), so a single
       re-seed may land in a new class and need another round. Empirically the
       per-open anchor drift draws ~+-1.3 ms (modal) and hits inside +-500 us
       with ~27% probability per attempt; 6 attempts left a real miss tail
       (acc500 matrix: run 8 exhausted 6/6 with a 1.38 ms session error, i.e.
       the >1 ms complaint reproduced). 16 attempts shrink the all-miss tail to
       ~1%; each attempt costs ~3 s (open -> measure -> deinit), and only
       unlucky boots pay for the extra rounds -- the first-hit stop stays.
       每次开流的锚延迟 L 可能在重开时跳档（冷开 ~46.7ms → 过渡 ~45.3ms →
       温稳定点 ~41.4ms），一次重接种可能落进新档而需要再补一轮。实测每次
       开流的锚漂移抽签以 ~±1.3ms 为众数，单签命中 ±500µs 概率 ~27%；6 轮
       存在真实失手尾（acc500 矩阵 run 8 六签全失，会话误差 1.38ms，即用户
       报障的 >1ms 复现）。16 轮把全失手尾巴压到 ~1%；每轮约 3s（开流→测量
       →反初始化），正常开机会话不受影响（首签命中即停），只有霉运开机才
       多付额外轮次。 */
    constexpr int kMaxAttempts = 16;
    const long long target = (cfg.grid_phase_us % kGridUs + kGridUs) % kGridUs;
    int64_t latency = cfg.grid_latency_us;
    long long resid = kGridUs;

    /* Start the live open, pull one frame and measure its exposure-start
       phase; then stop. Also re-anchor the wall-epoch shift on that measured
       frame (exact boot-epoch -> wall latch mapping, one pipeline latency
       after the trigger: ~115-140 ms on the board). Outputs the measured
       phase, its signed residual against the target and the implied true
       anchor latency L_true = (phi - sm - adj) mod 100 ms; the caller feeds
       L_true back as the next latency. Used by the reopen lottery below.
       启动活开流、取一帧测其曝光起点相位后停止；并在该被测帧上重锚墙上纪元
       平移（精确的开机纪元→墙上门闩映射，晚触发一个流水线延迟：板端约
       115–140ms）。输出实测相位、对目标的带符号残差与隐含真锚延迟
       L_true = (φ − sm − adj) mod 100ms；调用方把 L_true 回喂为下一延迟。
       供下方重开抽签使用。 */
    auto measure_open = [&](long long *phi_out, long long *resid_out,
                            long long *l_true_out) -> Status {
        if(start(CamIndex::Left) != Status::Ok)
            return Status::HwError;
        uint64_t trig_ns = 0, ts_ns = 0;
        const Status fr = get_frame(CamIndex::Left,
                                    use_native ? VflowType::Native : VflowType::Rectify,
                                    my.data(), muv.data(), mw, mh, mw, mw,
                                    &ts_ns, &trig_ns, 2000);
        stop();
        if(fr != Status::Ok){
            printf("[grid-lock] servo measure failed (rc=%d)\n",
                   static_cast<int>(fr));
            fflush(stdout);
            return fr;
        }
        const long long phi = static_cast<long long>(trig_ns / 1000ULL) % kGridUs;
        const long long sm  = vin_last_setattr_mod_rx0_us();
        const long long adj = vin_last_grid_adj_rx0_us();
        const long long l_true = ((phi - sm - adj) % kGridUs + kGridUs) % kGridUs;
        long long r = ((phi - target) % kGridUs + kGridUs) % kGridUs;
        if(r > kGridUs / 2LL)r -= kGridUs;
        /* Calibrate the wall-epoch shift on the measured frame itself. The
           anchor law gives exposure_wall = sw + L + adj + n*100 ms for the
           n-th frame after set_attr; the mod form L alone cannot tell n, and
           get_frame pulls whatever frame is latest (~20 periods after set_attr
           here, i.e. n = 20). The returned frame is one pipeline latency old
           (~115-140 ms on the board: trigger -> completion -> pop), so its age
           is one full period more than the mod-derived value; now - age names
           its exposure start exactly, for any n. wall_offset_ns =
           (now - age) - latch maps the boot-epoch latch onto the PTP wall;
           every later frame inherits it because both tick 1:1 between frames.
           The mask of CLOCK_MONOTONIC sampled in init_pass is only a fallback
           for grid_lock=false: the latch epoch can sit whole seconds away from
           CLOCK_MONOTONIC (measured +6.8 s on one board), which is exactly
           the K-class offset this pair removes.
           以被测帧自身校准墙上纪元平移：锚律给出曝光墙上时刻 = sw + L + adj
           + n*100ms，但取模后的 L 无法确定 n，而 get_frame 返回的恰是当时
           最新一帧（此处约在 set_attr 后 ~20 周期，n=20）。返回帧老于其触发
           沿一个流水线延迟（板端 ~115-140ms：触发→完成→取帧），比取模年龄
           多整整一个周期；now - age 即其曝光起点墙上精确时刻，与 n 无关。
           平移 = (now-age) - 门闩，把开机纪元门闩映射到 PTP 墙；帧间两者
           1:1 走时，后续每帧继承同一平移。init_pass 采样的 CLOCK_MONOTONIC
           掩模只是 grid_lock=false 的兜底：门闩纪元可能与 CLOCK_MONOTONIC
           差整秒（某板实测 +6.8s），正是该锚点对消除的 K 类偏移。 */
        const long long sw = vin_last_setattr_full_rx0_us();
        if(sw >= 0 && trig_ns > 0){
            struct timespec nrt;
            clock_gettime(CLOCK_REALTIME, &nrt);
            const long long now_us = static_cast<long long>(nrt.tv_sec) * 1000000LL +
                                     static_cast<long long>(nrt.tv_nsec / 1000);
            /* The frame handed back by get_frame completes image-pipeline
               latency after its trigger: measured ~115-140 ms on the board,
               i.e. one full 100 ms period MORE than the mod-derived age. The
               trigger latches tick 1:1 with the wall, so folding the extra
               period in removes the wrap and the shift names the exposure
               start exactly; the pipeline lag itself stays out of the stamp
               (it is pure transport, the fusion side recomputes it). Env
               DSC_SERVO_AGE_WRAP_US overrides the assumed 100 ms wrap.
               get_frame 交还的帧晚于其触发沿一个图像流水线延迟：板端实测约
               115-140ms，即比取模得到的年龄多整整一个 100ms 周期。门闩与墙
               1:1 走时，把多出的周期并回即可消掉回绕，平移量精确指点曝光起
               点；流水线延迟本身不进戳（纯传输，融合端自会重算）。环境变量
               DSC_SERVO_AGE_WRAP_US 可覆盖假定的 100ms 回绕。 */
            long long age_wrap_us = 100000LL;
            const char *wrap_env = std::getenv("DSC_SERVO_AGE_WRAP_US");
            if(wrap_env != nullptr){
                const long long v = atoll(wrap_env);
                if(v >= 0)age_wrap_us = v;
            }
            long long age_us = (now_us - sw - l_true - adj) % kGridUs;
            if(age_us < 0)age_us += kGridUs;
            age_us += age_wrap_us;
            impl_->wall_offset_ns =
                (now_us - age_us) * 1000LL - static_cast<long long>(trig_ns);
            impl_->wall_domain_valid = true;   // anchor-pair calibration: exact boot-epoch -> wall mapping. 锚点对校准：精确的开机纪元→墙上映射。
            if(std::getenv("DSC_SERVO_DBG") != nullptr){
                printf("[servo-dbg] trig=%lluus now=%lldus sw=%lldus L+adj=%lldus age=%lldus(%lld+wrap) D=%lldns\n",
                       (unsigned long long)(trig_ns / 1000ULL), now_us, sw,
                       l_true + adj, age_us, age_us - age_wrap_us,
                       (long long)impl_->wall_offset_ns);
                fflush(stdout);
            }
        }
        if(phi_out)*phi_out = phi;
        if(resid_out)*resid_out = r;
        if(l_true_out)*l_true_out = l_true;
        return Status::Ok;
    };

    for(int attempt = 0; attempt < kMaxAttempts; attempt++){
        if(attempt > 0){
            st = init_pass(cfg, native_cal, rectify_cal, target, latency);
            if(st != Status::Ok){
                printf("[grid-lock] servo attempt=%d reopen failed (rc=%d)\n",
                       attempt, static_cast<int>(st));
                fflush(stdout);
                return st;
            }
        }
        long long phi = 0, l_true = 0;
        const Status ms = measure_open(&phi, &resid, &l_true);
        if(ms != Status::Ok)
            return ms;
        latency = l_true;
        /* phi = measured exposure-start phase; resid = phi - target (signed);
           next_latency = anchor law output L for the NEXT open (phi - sm - adj)
           mod 100ms; the rx lines print the L the current open used. */
        printf("[grid-lock] servo attempt=%d phase=%lldus resid=%+lldus"
               " target=%lldus next_latency=%lldus -> %s\n",
               attempt, phi, resid, (long long)target, (long long)latency,
               (resid < 0 ? -resid : resid) <= kConvergeUs ? "converged" : "reopen");
        fflush(stdout);
        if((resid < 0 ? -resid : resid) <= kConvergeUs)
            break;
        if(attempt < kMaxAttempts - 1)
            deinit();
    }
    if((resid < 0 ? -resid : resid) > kConvergeUs)
        printf("[grid-lock] servo did not converge: resid=%+lldus, camera keeps last phase\n", resid);
    return Status::Ok;
}

bool Pipeline::frame_stamp_wall_domain() const
{
    return impl_ && impl_->wall_domain_valid;
}

int64_t Pipeline::wall_offset_ns() const
{
    return impl_ ? impl_->wall_offset_ns : 0;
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

    hbn_vnode_image_t img;
    memset(&img, 0, sizeof(img));
    if(hbn_vnode_getframe(c.out_node[s], c.out_chn[s], timeout_ms, &img) != 0)
        return Status::Timeout;

    if((uint32_t)img.buffer.width != width || (uint32_t)img.buffer.height != height){
        hbn_vnode_releaseframe(c.out_node[s], c.out_chn[s], &img);
        return Status::ParamError;
    }

    const int64_t trigger_value_ns = trigger_ts_ns(img.info);
    const uint64_t ts_ns = frame_ts_ns(img.info, impl_->timestamp_exposure_start);
    if(impl_->latch_debug){
        const int64_t tv_value_ns =
            static_cast<int64_t>(img.info.tv.tv_sec) * 1000000000LL +
            static_cast<int64_t>(img.info.tv.tv_usec) * 1000LL;
        printf("[latch] trig=%lld.%09lld tv=%lld.%09lld dt=%+.3fms trig_phase=%.3fms tv_phase=%.3fms\n",
               (long long)(trigger_value_ns / 1000000000LL),
               (long long)(trigger_value_ns % 1000000000LL),
               (long long)(tv_value_ns / 1000000000LL),
               (long long)(tv_value_ns % 1000000000LL),
               static_cast<double>(tv_value_ns - trigger_value_ns) / 1e6,
               static_cast<double>(trigger_value_ns % 100000000LL) / 1e6,
               static_cast<double>(tv_value_ns % 100000000LL) / 1e6);
        fflush(stdout);
    }

    if(ts_ns == 0){
        hbn_vnode_releaseframe(c.out_node[s], c.out_chn[s], &img);
        return Status::HwError;
    }

    /* Without the grid servo (grid_lock=false) the REALTIME-MONOTONIC sample
       from init_pass may sit whole seconds away from the latch epoch, so
       re-anchor the wall shift on the first live frame latch itself. Both
       image and IMU stamps inherit this single mapping, keeping the two
       streams mutually consistent to the latch's own precision. The constant
       one-pipeline-latency lead (~115-140 ms) left in every stamp is absorbed
       by the fusion side. The servo's anchor-pair calibration always wins
       (wall_domain_valid is already true when it ran).
       未开网格伺服（grid_lock=false）时，init_pass 的 REALTIME-MONOTONIC 采样
       可能与门闩纪元差整秒，故在首个活帧门闩本身上重锚墙上平移。图像与 IMU
       戳继承同一映射，双流在门闩自身精度上互相对齐。每个戳里残留的一个
       流水线延迟常数提前量（~115-140ms）由融合侧吸收。伺服锚点对校准始终
       优先（其运行后 wall_domain_valid 已为真）。 */
    if(!impl_->wall_domain_valid && !impl_->wall_fallback_calibrated){
        struct timespec rt;
        clock_gettime(CLOCK_REALTIME, &rt);
        impl_->wall_offset_ns =
            static_cast<int64_t>(rt.tv_sec) * 1000000000LL +
            static_cast<int64_t>(rt.tv_nsec) - static_cast<int64_t>(ts_ns);
        impl_->wall_fallback_calibrated = true;
    }

    for(uint32_t r = 0; r < height; ++r)
        memcpy(y + (std::size_t)r * y_stride,
               img.buffer.virt_addr[0] + (std::size_t)r * img.buffer.stride, width);
    for(uint32_t r = 0; r < height / 2; ++r)
        memcpy(uv + (std::size_t)r * uv_stride,
               img.buffer.virt_addr[1] + (std::size_t)r * img.buffer.stride, width);

    /* Stamp images in the wall-clock domain: boot-epoch latch + the shift
       calibrated by init() -- the phase servo's set_attr wall-anchor pair
       when grid_lock is on, or the live-open REALTIME - MONOTONIC sample
       otherwise. Both exposure-start and mid-exposure semantics shift
       identically. trigger stays raw so the phase servo math inside init()
       keeps seeing the unshifted latch.
       图像戳落墙上时钟域：开机纪元门闩 + init() 校准的平移 — grid_lock 开时
       用相位伺服的 set_attr 墙上锚点对，关时用生效开流的 REALTIME-MONOTONIC
       采样。曝光起点与中点两种语义同样平移。trigger 保持原值，init() 内相位
       伺服的运算仍基于未平移门闩。 */
    *timestamp_ns = ts_ns + static_cast<uint64_t>(impl_->wall_offset_ns);
    *trigger_ns = static_cast<uint64_t>(trigger_value_ns > 0 ? trigger_value_ns : 0);

    hbn_vnode_releaseframe(c.out_node[s], c.out_chn[s], &img);
    return Status::Ok;
}

}
}
