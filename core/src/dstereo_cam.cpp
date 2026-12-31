/**
 * @file dsc.cpp
 * @brief C API for capture and calibration.
 * @brief 采集与标定的 C 接口。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "dstereo_cam.h"

#include "types.hpp"

#include "base/fifo/fifo.hpp"
#include "base/tracker/tracker.hpp"

#include "devices/eeprom/eeprom.hpp"
#include "devices/imu/imu.hpp"
#include "devices/pipeline/pipeline.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <pthread.h>
#include <sched.h>
#include <thread>
#include <unistd.h>
#include <utility>

using namespace dsc;

static dsc_err_t to_err(Status st)
{
    switch (st) {
    case Status::Ok:          return DSC_OK;
    case Status::ParamError:  return DSC_PARAM_ERROR;
    case Status::Unsupported: return DSC_UNSUPPORTED;
    case Status::NotFound:    return DSC_NOT_FOUND;
    case Status::HwError:     return DSC_HW_ERROR;
    case Status::Timeout:     return DSC_TIMEOUT;
    case Status::ThreadClosed:return DSC_THREAD_CLOSED;
    }
    return DSC_HW_ERROR;
}

// One stream kind's "new data queued" ledger. Frames and IMU have separate ledgers so
// their waiters do not wake each other; each wait function has at most one waiter.
// 一种流的“有新数据入队”台账。帧与 IMU 各自有独立台账，等待者互不唤醒；
// 每个等待接口同一时间最多一个等待者。
struct Arrival {
    std::mutex mtx;
    std::condition_variable cv;
    uint64_t count = 0;   // bumped by the producer each time it queues data 生产者每次入队后递增
    uint64_t seen = 0;    // value of count at the last DSC_OK return of a waiter 上次等待成功时的 count
};

struct dsc_device_s {
    std::mutex              mtx;   // Serializes public API operations; worker threads do not acquire it. 串行化公共 API 操作；工作线程不获取该锁。

    std::unique_ptr<eeprom::Eeprom>     eeprom;
    std::unique_ptr<imu::Imu>           imu;
    std::unique_ptr<pipeline::Pipeline> pipeline;

    // Structured stream encapsulation 结构化的流封装
    struct CameraStream {
        bool enabled = false;
        uint32_t width = 0, height = 0;
        dsc_stereo_layout_t layout = DSC_STEREO_LAYOUT_NONE;

        // Native and Rectify each have their own independent virtual internal and external parameters
        // Native 和 Rectify 有独立的虚拟内外参
        StereoImuModel cal;

        // Buffer for independent frames 独立帧的缓冲区
        std::unique_ptr<
            base::Fifo<
                std::array<
                    dsc_image_nv12_t, static_cast<std::size_t>(CamIndex::Num)
                >>> frames;
        // Buffer for stitching frames 拼接帧的缓冲区
        std::unique_ptr<
            base::Fifo<
                dsc_image_nv12_t
            >> stereo_frames;

    }stream[static_cast<std::size_t>(DSC_VFLOW_TYPE_NB)];

    std::unique_ptr<base::Fifo<dsc_imu_packet_t>> imu_fifo;

    std::thread              camera_thread;
    std::thread              imu_thread;
    // With an IMU, wait for a batch ending in FSYNC before starting camera capture.
    // 有 IMU 时，等到某批数据的末包带 FSYNC 标记后再启动相机采集。
    std::atomic<bool>        camera_on{false};
    // Runtime faults stay latched until deinit().
    // 运行中的故障状态保留到 deinit()。
    std::atomic<Status>      state{Status::ThreadClosed};
    Arrival                  frame_arrival;
    Arrival                  imu_arrival;

    // The camera and IMU threads share the timestamp tracker.
    // 相机和 IMU 线程共用时间戳跟踪器。
    std::mutex tracker_mtx;
    std::unique_ptr<base::TimestampTracker> tracker;

    uint64_t imu_group_delay_ns = 0;
    // Camera-trigger rising edge to the FSYNC latch edge (the LPWM pulse width); 0 when FSYNC latches on the rising edge.
    // 相机触发上升沿到 FSYNC 锁存边沿的时长（LPWM 脉宽）；FSYNC 锁存上升沿时为 0。
    uint64_t imu_fsync_edge_delay_ns = 0;
    uint32_t fps = 0;
    // IMU output rate the sensor was configured for, Hz
    // 传感器配置的 IMU 输出频率，单位 Hz
    uint32_t imu_odr_hz = 0;
    uint16_t accel_fsr_g = 0, gyro_fsr_dps = 0;
    CamIndex fsync_camera = CamIndex::Right;
};

/* ---- Calibration helpers (3x3 row-major) 标定辅助函数（3x3 行主序） ---- */

static void mat33_mul(const double *A, const double *B, double *C)   // C = A * B（矩阵相乘）
{
    for(int i = 0; i < 3; i++)
        for(int j = 0; j < 3; j++)
            C[i*3+j] = A[i*3+0]*B[0*3+j] + A[i*3+1]*B[1*3+j] + A[i*3+2]*B[2*3+j];
}

static void mat33_t_mul(const double *A, const double *B, double *C)   // C = A^T * B（A 的转置乘以 B）
{
    for(int i = 0; i < 3; i++)
        for(int j = 0; j < 3; j++)
            C[i*3+j] = A[0*3+i]*B[0*3+j] + A[1*3+i]*B[1*3+j] + A[2*3+i]*B[2*3+j];
}

static void mat33_mul_t(const double *A, const double *B, double *C)   // C = A * B^T（A 乘以 B 的转置）
{
    for(int i = 0; i < 3; i++)
        for(int j = 0; j < 3; j++)
            C[i*3+j] = A[i*3+0]*B[j*3+0] + A[i*3+1]*B[j*3+1] + A[i*3+2]*B[j*3+2];
}

static void mat33_mul_vec(const double *A, const double *v, double *out)   // out = A * v（矩阵乘以向量）
{
    for(int i = 0; i < 3; i++)
        out[i] = A[i*3+0]*v[0] + A[i*3+1]*v[1] + A[i*3+2]*v[2];
}

static void mat33_t_mul_vec(const double *A, const double *v, double *out)   // out = A^T * v（A 的转置乘以向量）
{
    for(int i = 0; i < 3; i++)
        out[i] = A[0*3+i]*v[0] + A[1*3+i]*v[1] + A[2*3+i]*v[2];
}

static std::pair<double*, double*> frame_extrinsics(StereoImuModel &cal, dsc_reference_frame_t frame)
{
    switch(frame){
        case DSC_REF_CAMERA_RIGHT: return {cal.cam_right_R, cal.cam_right_T};
        case DSC_REF_CAMERA_LEFT:  return {cal.cam_left_R,  cal.cam_left_T};
        case DSC_REF_IMU:          return {cal.imu_R,       cal.imu_T};
        default:                     return {nullptr, nullptr};
    }
}

/* ---- Background threads 后台线程 ---- */

// Record one arrival and wake the waiters. Called by the worker threads; never takes dev->mtx.
// 记录一次到达并唤醒等待者。由工作线程调用；不获取 dev->mtx。
static void notify_arrival(Arrival &arrival)
{
    {
        std::lock_guard<std::mutex> lock(arrival.mtx);
        ++arrival.count;
    }
    arrival.cv.notify_all();
}

// Wake both streams' waiters after a state change. Locking each mutex pairs with
// the waiters' predicate, so a stop or fault cannot slip in before the sleep.
// 状态变化后唤醒两路等待者。分别持锁与等待者的谓词配对，停止或故障不会
// 恰好插到等待者检查谓词和入睡之间。
static void wake_waiters(dsc_device_t *dev)
{
    {std::lock_guard<std::mutex> lock(dev->frame_arrival.mtx);}
    {std::lock_guard<std::mutex> lock(dev->imu_arrival.mtx);}
    dev->frame_arrival.cv.notify_all();
    dev->imu_arrival.cv.notify_all();
}

// Latch a fault or a failed start and wake the waiters, the same way stop_locked() does.
// 锁存故障或启动失败并唤醒等待者，与 stop_locked() 的做法一致。
static void latch_state(dsc_device_t *dev, Status st)
{
    dev->state.store(st);
    wake_waiters(dev);
}

static void imu_thread_func(dsc_device_t *dev)
{
    // SCHED_FIFO 50: 100 kHz I2C polling runs near capacity; preemption
    // shows as 15-30 ms late samples.
    // SCHED_FIFO 50：100 kHz I2C 轮询接近满负荷，被抢占几毫秒就是 15~30 ms 晚到。
    sched_param sp{};
    sp.sched_priority = 50;
    (void)pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    const double accel_scale = (double)dev->accel_fsr_g * 9.80665 / 32768.0;
    const double gyro_scale  = (double)dev->gyro_fsr_dps * 3.14159265358979323846 / 180.0 / 32768.0;

    ImuHwFifo16Packet raw[128]; // hardware FIFO holds up to 128 packets 硬件 FIFO 最多可容纳 128 个数据包
    bool camera_released = false;

    while(dev->state.load() == Status::Ok) {
        if(dev->imu->full()){latch_state(dev, Status::HwError);return ;}

        std::size_t n = 0;
        Status st = dev->imu->read(raw, 128, &n);
        // An empty FIFO is normal; a bus/FIFO error is terminal and must wake waiters.
        // FIFO 为空属正常；总线或 FIFO 读取错误是终态，必须唤醒等待者。
        if(st != Status::Ok){latch_state(dev, st);return ;}
        if(n == 0) { usleep(1000); continue; }

        if(!camera_released){
            if(raw[n - 1].is_fsync){
                dev->camera_on.store(true);
                camera_released = true;
            }
            continue;
        }

        bool queued = false;
        for(std::size_t i = 0; i < n; ++i){
            const auto &p = raw[i];
            // delta_time_us counts from the latched FSYNC edge; place the sample on the rising edge the camera stamps use.
            // delta_time_us 从锁存的 FSYNC 边沿起算；这里把采样落到相机时间戳所用的上升沿上。
            uint64_t delta_ns = static_cast<uint64_t>(p.delta_time_us) * 1000 + dev->imu_fsync_edge_delay_ns;
            uint64_t timestamp_ns;
            {
                std::lock_guard<std::mutex> lock(dev->tracker_mtx);
                timestamp_ns = dev->tracker->get_slave_timestamp(p.is_fsync, p.is_fsync ? &delta_ns : nullptr);
            }
            if(timestamp_ns <= dev->imu_group_delay_ns)continue;

            dsc_imu_packet_t pkt{};
            for(std::size_t axis = 0; axis < 3; ++axis){
                pkt.accel[axis] = static_cast<float>(p.accel[axis] * accel_scale);
                pkt.gyro[axis] = static_cast<float>(p.gyro[axis] * gyro_scale);
            }
            pkt.temp = static_cast<float>(p.temp) / 2.07f + 25.0f;
            pkt.is_fsync = p.is_fsync;
            // Compensate the published sample, not the tracker's FSYNC timebase.
            // 补偿对外发布的采样，而不是跟踪器的 FSYNC 时基。
            pkt.timestamp_ns = timestamp_ns - dev->imu_group_delay_ns;
            if(dev->imu_fifo->push(pkt))queued = true;
        }
        // One wake-up per read() batch, whether the waiter drains the batch in one call or loops.
        // 每次 read() 批次只唤醒一次；等待者一次取空整批或循环取都由它自己决定。
        if(queued)notify_arrival(dev->imu_arrival);
        if(dev->state.load() != Status::Ok)break;
    }
}

static void free_image(dsc_image_nv12_t &image)
{
    free(image.data);
    image.data = nullptr;
}

static bool make_stereo(
    const std::array<dsc_image_nv12_t, static_cast<std::size_t>(CamIndex::Num)> &pair,
    dsc_stereo_layout_t layout, dsc_image_nv12_t *out)
{
    const std::size_t L = static_cast<std::size_t>(CamIndex::Left);
    const std::size_t R = static_cast<std::size_t>(CamIndex::Right);
    const uint32_t width  = pair[0].width;
    const uint32_t height = pair[0].height;
    const uint32_t hue = width * height;

    uint32_t out_width = width, out_height = height;
    uint32_t stride = width;
    if(layout == DSC_STEREO_LAYOUT_LEFT_RIGHT || layout == DSC_STEREO_LAYOUT_RIGHT_LEFT){
        out_width = width * 2;
        stride = width * 2;
    } else if(layout == DSC_STEREO_LAYOUT_TOP_BOTTOM ||
              layout == DSC_STEREO_LAYOUT_BOTTOM_TOP){
        out_height = height * 2;
    } else {
        return false;
    }

    uint8_t *data = static_cast<uint8_t *>(
        malloc(static_cast<std::size_t>(out_width) * out_height * 3 / 2));
    if(data == nullptr)return false;

    uint8_t *dst_y  = data;
    uint8_t *dst_uv = data + static_cast<std::size_t>(out_width) * out_height;
    const uint8_t *ly = pair[L].data;
    const uint8_t *lu = pair[L].data + hue;
    const uint8_t *ry = pair[R].data;
    const uint8_t *ru = pair[R].data + hue;

    const std::size_t luma = static_cast<std::size_t>(width) * height;
    const std::size_t chroma = luma / 2;

    switch(layout){
        case DSC_STEREO_LAYOUT_LEFT_RIGHT:
            for(uint32_t row = 0; row < height; row++){
                uint8_t *dst = dst_y + static_cast<std::size_t>(row) * stride;
                memcpy(dst, ly + static_cast<std::size_t>(row) * width, width);
                memcpy(dst + width, ry + static_cast<std::size_t>(row) * width, width);
            }
            for(uint32_t row = 0; row < height / 2; row++){
                uint8_t *dst = dst_uv + static_cast<std::size_t>(row) * stride;
                memcpy(dst, lu + static_cast<std::size_t>(row) * width, width);
                memcpy(dst + width, ru + static_cast<std::size_t>(row) * width, width);
            }
            break;
        case DSC_STEREO_LAYOUT_RIGHT_LEFT:
            for(uint32_t row = 0; row < height; row++){
                uint8_t *dst = dst_y + static_cast<std::size_t>(row) * stride;
                memcpy(dst, ry + static_cast<std::size_t>(row) * width, width);
                memcpy(dst + width, ly + static_cast<std::size_t>(row) * width, width);
            }
            for(uint32_t row = 0; row < height / 2; row++){
                uint8_t *dst = dst_uv + static_cast<std::size_t>(row) * stride;
                memcpy(dst, ru + static_cast<std::size_t>(row) * width, width);
                memcpy(dst + width, lu + static_cast<std::size_t>(row) * width, width);
            }
            break;
        case DSC_STEREO_LAYOUT_TOP_BOTTOM:
            memcpy(dst_y, ly, luma);
            memcpy(dst_y + luma, ry, luma);
            memcpy(dst_uv, lu, chroma);
            memcpy(dst_uv + chroma, ru, chroma);
            break;
        case DSC_STEREO_LAYOUT_BOTTOM_TOP:
            memcpy(dst_y, ry, luma);
            memcpy(dst_y + luma, ly, luma);
            memcpy(dst_uv, ru, chroma);
            memcpy(dst_uv + chroma, lu, chroma);
            break;
        default:
            free(data);
            return false;
    }

    out->data = data;
    out->width = out_width;
    out->height = out_height;
    return true;
}

static void camera_thread_func(dsc_device_t *dev)
{
    while(dev->state.load() == Status::Ok && !dev->camera_on.load())usleep(1000);
    if(dev->state.load() != Status::Ok)return ;

    const Status st_start = dev->pipeline->start(dev->fsync_camera);
    if(st_start != Status::Ok){latch_state(dev, st_start);return ;}

    const uint64_t cycle_ns = 1000000000ULL / dev->fps / 2;
    const std::size_t eyes = static_cast<std::size_t>(CamIndex::Num);

    // Timestamp frames at the estimated exposure midpoint; anchor the tracker on the FSYNC trigger.
    // 帧时间戳取估算的曝光中点，跟踪器仍以 FSYNC 触发沿为锚。
    const CamIndex F = dev->fsync_camera;
    const CamIndex O = (F == CamIndex::Right) ? CamIndex::Left : CamIndex::Right;
    const std::size_t fi = static_cast<std::size_t>(F);
    const std::size_t oi = static_cast<std::size_t>(O);

    while(dev->state.load() == Status::Ok){
        // Every enabled stream is drained once per cycle so neither FIFO backs up.
        // 每轮把所有启用的流都取一遍，避免任何一路 FIFO 积压。
        for(const VflowType type : {VflowType::Native, VflowType::Rectify}){
            auto &stream = dev->stream[static_cast<std::size_t>(type)];
            if(!stream.enabled)continue;

            const uint32_t width  = stream.width;
            const uint32_t height = stream.height;

            std::array<dsc_image_nv12_t, eyes> frame{};
            uint8_t *y[eyes]  = {nullptr, nullptr};
            uint8_t *uv[eyes] = {nullptr, nullptr};
            uint64_t ts[eyes] = {0, 0};
            uint64_t sys[eyes] = {0, 0};
            uint64_t trig[eyes] = {0, 0};

            const std::size_t bytes = static_cast<std::size_t>(width) * height * 3 / 2;
            bool allocated = true;
            for(std::size_t i = 0; i < eyes; i++){
                frame[i].data = static_cast<uint8_t *>(malloc(bytes));
                if(frame[i].data == nullptr){
                    allocated = false;
                    break;
                }
                frame[i].width  = width;
                frame[i].height = height;
                y[i]  = frame[i].data;
                uv[i] = frame[i].data + static_cast<std::size_t>(width) * height;
            }
            if(!allocated){
                for(auto &image : frame)free_image(image);
                latch_state(dev, Status::HwError);
                return;
            }

            Status st = dev->pipeline->get_frame(F, type, y[fi], uv[fi],
                                                 width, height, width, width,
                                                 &ts[fi], &sys[fi], &trig[fi], 100);
            if(st == Status::HwError){
                latch_state(dev, st);
                for(auto &image : frame)free_image(image);
                return;
            }
            if(st != Status::Ok){
                // A discarded first frame still reports its trigger edge; anchor the tracker on it
                // so the IMU FSYNC packets keep matching the frame they were latched in.
                // 被丢弃的首帧仍上报触发沿；用它锚定跟踪器，IMU FSYNC 包才能继续对上所在的帧。
                if(dev->tracker && trig[fi]){
                    std::lock_guard<std::mutex> lock(dev->tracker_mtx);
                    dev->tracker->update_master_timestamp_ns(trig[fi]);
                }
                for(auto &image : frame)free_image(image);
                continue;
            }
            // Only the FSYNC eye's edge feeds the tracker, here and on the lag path below:
            // both eyes share one LPWM trigger, so the other eye's edge adds nothing.
            // 只有 FSYNC 目的沿喂给跟踪器（此处和下面的滞后重取路径）：双目共用一个
            // LPWM 触发，另一目的沿没有额外信息。
            if(dev->tracker){
                std::lock_guard<std::mutex> lock(dev->tracker_mtx);
                dev->tracker->update_master_timestamp_ns(trig[fi]);
            }

            st = dev->pipeline->get_frame(O, type, y[oi], uv[oi],
                                          width, height, width, width,
                                          &ts[oi], &sys[oi], &trig[oi], 100);
            if(st == Status::HwError){
                latch_state(dev, st);
                for(auto &image : frame)free_image(image);
                return;
            }
            if(st != Status::Ok){
                for(auto &image : frame)free_image(image);
                continue;
            }

            // Refetch the older eye until the pair is within half a frame period.
            // 重取较旧的一目，直到两帧时间差不超过半个帧周期。
            bool paired = true;
            for(;;){
                const uint64_t d = (ts[fi] > ts[oi]) ? (ts[fi] - ts[oi]) : (ts[oi] - ts[fi]);
                if(d <= cycle_ns)break;
                if(dev->state.load() != Status::Ok){
                    paired = false;
                    break;
                }

                const std::size_t lag = (ts[fi] < ts[oi]) ? fi : oi;
                const CamIndex lag_idx = (lag == fi) ? F : O;
                st = dev->pipeline->get_frame(lag_idx, type, y[lag], uv[lag],
                                              width, height, width, width,
                                              &ts[lag], &sys[lag], &trig[lag], 100);
                if(st == Status::HwError){
                    latch_state(dev, st);
                    for(auto &image : frame)free_image(image);
                    return;
                }
                if(st != Status::Ok){
                    paired = false;
                    break;
                }
                if(dev->tracker && lag == fi){
                    std::lock_guard<std::mutex> lock(dev->tracker_mtx);
                    dev->tracker->update_master_timestamp_ns(trig[fi]);
                }
            }
            if(!paired){
                for(auto &image : frame)free_image(image);
                continue;
            }

            frame[static_cast<std::size_t>(CamIndex::Right)].timestamp_ns =
                ts[static_cast<std::size_t>(CamIndex::Right)];
            frame[static_cast<std::size_t>(CamIndex::Left)].timestamp_ns =
                ts[static_cast<std::size_t>(CamIndex::Left)];
            for(std::size_t i = 0; i < eyes; i++)
                frame[i].sys_timestamp_ns = sys[i];

            dsc_image_nv12_t combined{};
            const bool stitched = stream.layout != DSC_STEREO_LAYOUT_NONE;
            if(stitched){
                if(!make_stereo(frame, stream.layout, &combined)){
                    latch_state(dev, Status::HwError);
                    for(auto &image : frame)free_image(image);
                    return;
                }
                // The combined frame is stamped with the midpoint of both eyes.
                // 合并帧取左右目时间戳的中值。
                const uint64_t ts_right = ts[static_cast<std::size_t>(CamIndex::Right)];
                const uint64_t ts_left  = ts[static_cast<std::size_t>(CamIndex::Left)];
                const uint64_t ts_lo = ts_right < ts_left ? ts_right : ts_left;
                const uint64_t ts_hi = ts_right < ts_left ? ts_left : ts_right;
                combined.timestamp_ns = ts_lo + (ts_hi - ts_lo) / 2;
                const uint64_t sys_right = sys[static_cast<std::size_t>(CamIndex::Right)];
                const uint64_t sys_left  = sys[static_cast<std::size_t>(CamIndex::Left)];
                const uint64_t sys_lo = sys_right < sys_left ? sys_right : sys_left;
                const uint64_t sys_hi = sys_right < sys_left ? sys_left : sys_right;
                // Both eyes must carry a kernel stamp; otherwise the combined frame has none.
                // 两目都带内核时间戳时合并帧才有，否则视为没有。
                combined.sys_timestamp_ns = (sys_right > 0 && sys_left > 0) ?
                    sys_lo + (sys_hi - sys_lo) / 2 : 0;
            }

            bool queued = stream.frames->push(frame);
            if(!queued)
                for(auto &image : frame)free_image(image);

            if(stitched){
                const bool stereo_queued = stream.stereo_frames->push(combined);
                queued = queued || stereo_queued;
                if(!stereo_queued)
                    free_image(combined);
            }
            if(queued)notify_arrival(dev->frame_arrival);
        }
    }
}

// Stop and join the worker threads. The caller must hold dev->mtx.
// 停止并等待工作线程退出。调用方必须持有 dev->mtx。
static void stop_locked(dsc_device_t *dev)
{
    Status expected = Status::Ok;
    dev->state.compare_exchange_strong(expected, Status::ThreadClosed);
    wake_waiters(dev);

    if(!dev->camera_thread.joinable() && !dev->imu_thread.joinable())return;
    if(dev->camera_thread.joinable())dev->camera_thread.join();
    if(dev->imu_thread.joinable())dev->imu_thread.join();
    dev->pipeline->stop();
    if(dev->imu)dev->imu->stop();
}

// Map a non-running state for the wait APIs. A latched Status::Timeout is a terminal
// fault, never the ordinary "no arrival within timeout_ms" deadline.
// 等待接口对非运行态的映射。锁存的 Status::Timeout 是终态故障，绝不能被当成
// 普通的“timeout_ms 内没有到达”。
static dsc_err_t wait_state_err(Status st)
{
    return st == Status::Timeout ? DSC_HW_ERROR : to_err(st);
}

// Block until the stream posts a new arrival, the device leaves the running state, or the timeout expires.
// Only the arrival's own mutex is held (never dev->mtx), so dsc_stop() and the getters stay callable while waiting.
// 阻塞到该流有新到达、设备离开运行态或超时为止。只持有该台账自己的互斥锁（从不持 dev->mtx），
// 因此等待期间 dsc_stop() 和各取数接口仍可调用。
static dsc_err_t wait_arrival(
    dsc_device_t *dev,
    uint32_t timeout_ms,
    Arrival &arrival)
{
    std::unique_lock<std::mutex> lock(arrival.mtx);
    if(const Status st = dev->state.load(); st != Status::Ok)return wait_state_err(st);
    const bool arrived = arrival.cv.wait_for(lock, std::chrono::milliseconds(timeout_ms), [&]{
        return dev->state.load() != Status::Ok || arrival.count != arrival.seen;
    });
    if(const Status st = dev->state.load(); st != Status::Ok)return wait_state_err(st);
    if(!arrived)return DSC_TIMEOUT;
    arrival.seen = arrival.count;
    return DSC_OK;
}

/* ---- Public C API 公共 C 接口 ---- */

extern "C" {

#ifndef DSC_VERSION
#  define DSC_VERSION "unknown"
#endif

const char *dsc_version(void)
{
    return DSC_VERSION;
}

#ifndef DSC_PLATFORM
#  define DSC_PLATFORM "unknown"
#endif

const char *dsc_platform(void)
{
    return DSC_PLATFORM;
}

dsc_device_t *dsc_create()
{
    return new dsc_device_t;
}

void dsc_destroy(
    dsc_device_t *dev)
{
    delete dev;   // call dsc_deinit() first: destroying with running threads is undefined behavior 请先调用 dsc_deinit()：在线程仍在运行时销毁属于未定义行为
}

dsc_err_t dsc_init(
    dsc_device_t *dev,
    const dsc_config_t *cfg)
{
    if(dev == nullptr || cfg == nullptr)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(dev->eeprom || dev->pipeline || dev->imu)return DSC_PARAM_ERROR;

    const dsc_camera_config_t &cc = cfg->camera_config;
    if(cc.native_stereo_layout > DSC_STEREO_LAYOUT_BOTTOM_TOP ||
       cc.rectify_stereo_layout > DSC_STEREO_LAYOUT_BOTTOM_TOP)return DSC_PARAM_ERROR;
    if(!cc.native_vflow_enable && !cc.rectify_vflow_enable)return DSC_PARAM_ERROR;
    if((cc.native_vflow_enable && (!cc.native_output_width || !cc.native_output_height)) ||
       (cc.rectify_vflow_enable && (!cc.rectify_output_width || !cc.rectify_output_height)))
        return DSC_PARAM_ERROR;
    if(cfg->camera_fifo.depth < 2)return DSC_PARAM_ERROR;
    if(cfg->imu_config.bus_num > 0 && cfg->imu_fifo.depth < 2)return DSC_PARAM_ERROR;

    dev->stream[DSC_VFLOW_TYPE_NATIVE].enabled = cc.native_vflow_enable;
    dev->stream[DSC_VFLOW_TYPE_NATIVE].width   = cc.native_output_width;
    dev->stream[DSC_VFLOW_TYPE_NATIVE].height  = cc.native_output_height;
    dev->stream[DSC_VFLOW_TYPE_NATIVE].layout  = cc.native_stereo_layout;
    dev->stream[DSC_VFLOW_TYPE_RECTIFY].enabled = cc.rectify_vflow_enable;
    dev->stream[DSC_VFLOW_TYPE_RECTIFY].width   = cc.rectify_output_width;
    dev->stream[DSC_VFLOW_TYPE_RECTIFY].height  = cc.rectify_output_height;
    dev->stream[DSC_VFLOW_TYPE_RECTIFY].layout  = cc.rectify_stereo_layout;

    const bool eeprom_from_file =
        cfg->eeprom_config.from_file != nullptr && cfg->eeprom_config.from_file[0] != '\0';
    if(eeprom_from_file){
        dev->eeprom.reset(new eeprom::Eeprom(cfg->eeprom_config.from_file));
    } else {
        for(std::size_t i = 0; i < cfg->eeprom_config.bus_num; i++){
            dev->eeprom.reset(
                new eeprom::Eeprom(cfg->eeprom_config.bus[i], cfg->eeprom_config.addr));
            if(*dev->eeprom)break;
        }
    }
    if(dev->eeprom && !*dev->eeprom)dev->eeprom.reset();

    for(std::size_t i = 0; i < cfg->imu_config.bus_num; i++) {
        dev->imu.reset(
            new imu::Imu(cfg->imu_config.bus[i], cfg->imu_config.addr));
        if(*dev->imu)break;
    }
    if(dev->imu && !*dev->imu)dev->imu.reset();

    dev->pipeline.reset(
        new pipeline::Pipeline(
            cfg->camera_config.left_addr, cfg->camera_config.right_addr,
            cfg->camera_config.bus, cfg->camera_config.bus_num));
    if(!*dev->pipeline)return DSC_NOT_FOUND;

    // Every enabled stream needs its own copy of the EEPROM calibration.
    // 每个启用的流各持一份 EEPROM 标定副本。
    if(!dev->eeprom)return DSC_NOT_FOUND;
    StereoImuModel raw{};
    if(Status st = dev->eeprom->read(&raw); st != Status::Ok)return to_err(st);

    const uint8_t types[] = {DSC_VFLOW_TYPE_NATIVE, DSC_VFLOW_TYPE_RECTIFY};
    for(const uint8_t type : types){
        auto &stream = dev->stream[type];
        if(!stream.enabled)continue;
        stream.cal = raw;
        // The FIFO frees frames it evicts or still owns when destroyed.
        // FIFO 负责释放它淘汰的帧，以及销毁时仍持有的帧。
        stream.frames.reset(new base::Fifo<std::array<dsc_image_nv12_t, 2>>(
            cfg->camera_fifo.depth, static_cast<FifoMode>(cfg->camera_fifo.mode),
            [](std::array<dsc_image_nv12_t, 2> &pair){
                for(auto &image : pair)free_image(image);
            }));
        if(stream.layout != DSC_STEREO_LAYOUT_NONE)
            stream.stereo_frames.reset(new base::Fifo<dsc_image_nv12_t>(
                cfg->camera_fifo.depth, static_cast<FifoMode>(cfg->camera_fifo.mode),
                free_image));
    }
    dev->imu_fifo.reset(new base::Fifo<dsc_imu_packet_t>(
        cfg->imu_fifo.depth, static_cast<FifoMode>(cfg->imu_fifo.mode)));

    if(dev->imu) {
        ImuConfig ic{};
        ic.odr_hz       = cfg->imu_config.odr_hz;
        ic.accel_fsr_g  = cfg->imu_config.accel_fsr_g;
        ic.gyro_fsr_dps = cfg->imu_config.gyro_fsr_dps;
        ic.bw_sel       = cfg->imu_config.bw_sel;
        ic.fsync_falling_edge = cfg->imu_config.fsync_falling_edge;
        Status st = dev->imu->init(ic);
        if(st != Status::Ok)return to_err(st);
        // Read the delay before the IMU thread takes over I2C. Unsupported means no compensation.
        // 在 IMU 线程接管 I2C 前读取延迟。配置不支持时不补偿。
        dev->imu_group_delay_ns = 0;
        st = dev->imu->group_delay_ns(&dev->imu_group_delay_ns);
        if(st != Status::Ok && st != Status::Unsupported)return to_err(st);
        dev->imu_fsync_edge_delay_ns = ic.fsync_falling_edge ? pipeline::kTriggerPulseNs : 0;
    }

    dev->fps      = cc.fps;
    dev->imu_odr_hz  = cfg->imu_config.odr_hz;
    dev->accel_fsr_g  = cfg->imu_config.accel_fsr_g;
    dev->gyro_fsr_dps = cfg->imu_config.gyro_fsr_dps;
    dev->fsync_camera = (cc.fsync_camera == DSC_CAMERA_RIGHT_IDX)
                             ? CamIndex::Right : CamIndex::Left;

    {
        PipelineConfig pc{};
        memcpy(pc.bus_mipi_rx,    cc.bus_mipi_rx,    sizeof(pc.bus_mipi_rx));
        memcpy(pc.bus_reset_gpio, cc.bus_reset_gpio, sizeof(pc.bus_reset_gpio));
        pc.sensor_width   = cc.sensor_width;
        pc.sensor_height  = cc.sensor_height;
        pc.fps            = cc.fps;
        pc.line_length    = cc.line_length;
        pc.frame_length   = cc.frame_length;
        pc.tuning_file    = cc.tuning_file;
        // Expose the probed hardware EEPROM address to the camera module; a raw
        // image file has no hardware address. 把探测到的硬件 EEPROM 地址传给 camera
        // 模块；原始镜像文件没有硬件地址。
        pc.eeprom_addr    = eeprom_from_file ? 0 : cfg->eeprom_config.addr;
        pc.native_enable  = cc.native_vflow_enable;
        pc.native_output_width  = cc.native_output_width;
        pc.native_output_height = cc.native_output_height;
        pc.rectify_enable = cc.rectify_vflow_enable;
        pc.rectify_output_width  = cc.rectify_output_width;
        pc.rectify_output_height = cc.rectify_output_height;

        Status st = dev->pipeline->init(pc,
            &dev->stream[DSC_VFLOW_TYPE_NATIVE].cal,
            &dev->stream[DSC_VFLOW_TYPE_RECTIFY].cal);
        if(st != Status::Ok)return to_err(st);
    }

    return DSC_OK;
}

dsc_err_t dsc_deinit(
    dsc_device_t *dev)
{
    if(dev == nullptr)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);

    stop_locked(dev);

    dev->state.store(Status::ThreadClosed);
    dev->pipeline.reset();
    dev->imu.reset();
    dev->eeprom.reset();
    for(auto &stream : dev->stream){
        stream.enabled = false;
        stream.frames.reset();
        stream.stereo_frames.reset();
    }
    dev->imu_fifo.reset();
    dev->tracker.reset();
    return DSC_OK;
}

dsc_err_t dsc_start(
    dsc_device_t *dev)
{
    if(dev == nullptr)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);

    const Status st = dev->state.load();
    if(st == Status::Ok)return DSC_PARAM_ERROR;
    if(st != Status::ThreadClosed)return to_err(st);               // faulted: deinit() first 已故障：请先 deinit()
    if(!dev->pipeline)return DSC_PARAM_ERROR;
    if(dev->imu){
        if(dev->fps == 0 || dev->imu_odr_hz == 0)return DSC_PARAM_ERROR;
        // Match vin.c: truncate the LPWM period to whole microseconds before converting to ns.
        // 与 vin.c 一致：LPWM 周期先截断到整微秒，再换算为纳秒。
        dev->tracker = std::make_unique<base::TimestampTracker>(
            (1000000U / dev->fps) * 1000U, 1000000000ULL / dev->imu_odr_hz);
    }

    dev->camera_on = false;
    {
        std::lock_guard<std::mutex> lock(dev->frame_arrival.mtx);
        dev->frame_arrival.count = 0;
        dev->frame_arrival.seen = 0;
    }
    {
        std::lock_guard<std::mutex> lock(dev->imu_arrival.mtx);
        dev->imu_arrival.count = 0;
        dev->imu_arrival.seen = 0;
    }
    dev->state.store(Status::Ok);

    if(dev->imu) {
        Status s = dev->imu->start();
        if(s != Status::Ok) { latch_state(dev, Status::ThreadClosed); return to_err(s); }
        dev->imu_thread = std::thread(imu_thread_func, dev);
    } else {
        dev->camera_on = true;   // no IMU: skip the handshake, start streaming directly 无 IMU：跳过握手，直接开始取流
    }
    dev->camera_thread = std::thread(camera_thread_func, dev);

    return DSC_OK;
}

void dsc_stop(
    dsc_device_t *dev)
{
    if(dev == nullptr)return;
    std::lock_guard<std::mutex> lock(dev->mtx);
    stop_locked(dev);
}

/* ---- Camera data 相机数据 ---- */

size_t dsc_available_frames(
    dsc_device_t *dev,
    dsc_vflow_type_t vflow_type)
{
    if(dev == nullptr || vflow_type >= DSC_VFLOW_TYPE_NB)return 0;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(dev->state.load() != Status::Ok)return 0;
    const auto &stream = dev->stream[vflow_type];
    if(!stream.enabled || !stream.frames)return 0;
    return stream.frames->size();
}

size_t dsc_available_stereo_frames(
    dsc_device_t *dev,
    dsc_vflow_type_t vflow_type)
{
    if(dev == nullptr || vflow_type >= DSC_VFLOW_TYPE_NB)return 0;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(dev->state.load() != Status::Ok)return 0;
    const auto &stream = dev->stream[vflow_type];
    if(!stream.enabled || !stream.stereo_frames)return 0;
    return stream.stereo_frames->size();
}

dsc_err_t dsc_get_frame_nv12(
    dsc_device_t *dev,
    dsc_vflow_type_t vflow_type,
    dsc_image_nv12_t *image_left,
    dsc_image_nv12_t *image_right)
{
    if(dev == nullptr || image_left == nullptr || image_right == nullptr)
        return DSC_PARAM_ERROR;
    if(vflow_type >= DSC_VFLOW_TYPE_NB)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(const Status st = dev->state.load(); st != Status::Ok)return to_err(st);
    auto &stream = dev->stream[vflow_type];
    if(!stream.enabled || !stream.frames)return DSC_PARAM_ERROR;

    std::array<dsc_image_nv12_t, static_cast<std::size_t>(CamIndex::Num)> pair{};
    if(!stream.frames->pop(pair))return DSC_TIMEOUT;
    *image_right = pair[static_cast<std::size_t>(CamIndex::Right)];
    *image_left  = pair[static_cast<std::size_t>(CamIndex::Left)];
    return DSC_OK;
}

dsc_err_t dsc_get_stereo_frame_nv12(
    dsc_device_t *dev,
    dsc_vflow_type_t vflow_type,
    dsc_image_nv12_t *image)
{
    if(dev == nullptr || image == nullptr)return DSC_PARAM_ERROR;
    if(vflow_type >= DSC_VFLOW_TYPE_NB)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(const Status st = dev->state.load(); st != Status::Ok)return to_err(st);
    auto &stream = dev->stream[vflow_type];
    if(!stream.enabled || !stream.stereo_frames)return DSC_PARAM_ERROR;
    if(!stream.stereo_frames->pop(*image))return DSC_TIMEOUT;
    return DSC_OK;
}

/* ---- IMU data IMU 数据 ---- */

size_t dsc_available_imu(
    dsc_device_t *dev)
{
    if(dev == nullptr || !dev->imu || !dev->imu_fifo)return 0;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(dev->state.load() != Status::Ok)return 0;
    return dev->imu_fifo->size();
}

dsc_err_t dsc_get_imu_packet(
    dsc_device_t *dev,
    dsc_imu_packet_t *out)
{
    if(dev == nullptr || out == nullptr)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(const Status st = dev->state.load(); st != Status::Ok)return to_err(st);
    if(!dev->imu || !dev->imu_fifo)return DSC_PARAM_ERROR;
    if(!dev->imu_fifo->pop(*out))return DSC_TIMEOUT;
    return DSC_OK;
}

dsc_err_t dsc_wait_frames(
    dsc_device_t *dev,
    uint32_t timeout_ms)
{
    if(dev == nullptr)return DSC_PARAM_ERROR;
    return wait_arrival(dev, timeout_ms, dev->frame_arrival);
}

dsc_err_t dsc_wait_imu(
    dsc_device_t *dev,
    uint32_t timeout_ms)
{
    if(dev == nullptr || !dev->imu || !dev->imu_fifo)return DSC_PARAM_ERROR;
    return wait_arrival(dev, timeout_ms, dev->imu_arrival);
}

const char *dsc_get_imu_name(
    dsc_device_t *dev)
{
    if(dev == nullptr || !dev->imu)return nullptr;
    std::lock_guard<std::mutex> lock(dev->mtx);
    return dev->imu->name();
}

const char *dsc_get_imu_info(
    dsc_device_t *dev)
{
    if(dev == nullptr || !dev->imu)return nullptr;
    std::lock_guard<std::mutex> lock(dev->mtx);
    return dev->imu->info();
}

/* ---- Calibration 标定 ---- */

dsc_err_t dsc_get_camera_intrinsics(
    dsc_device_t *dev,
    dsc_vflow_type_t vflow_type,
    dsc_camera_index_t cam_idx,
    dsc_camera_intrinsics_t *intrinsics)
{
    if(dev == nullptr || intrinsics == nullptr)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(cam_idx != DSC_CAMERA_LEFT_IDX && cam_idx != DSC_CAMERA_RIGHT_IDX)return DSC_PARAM_ERROR;
    if(vflow_type >= DSC_VFLOW_TYPE_NB || !dev->stream[vflow_type].enabled)
        return DSC_PARAM_ERROR;
    const Status st = dev->state.load();
    if(st != Status::Ok && st != Status::ThreadClosed)return to_err(st);
    if(!dev->eeprom)return DSC_NOT_FOUND;

    const StereoImuModel &cal = dev->stream[vflow_type].cal;
    const CameraIntrinsics &src = (cam_idx == DSC_CAMERA_LEFT_IDX) ? cal.cam_left
                                                                    : cal.cam_right;
    intrinsics->fx = src.fx; intrinsics->fy = src.fy;
    intrinsics->cx = src.cx; intrinsics->cy = src.cy;
    memcpy(intrinsics->K, src.K, sizeof(src.K));
    memcpy(intrinsics->dist_coeffs, src.dist_coeffs, sizeof(src.dist_coeffs));
    intrinsics->dist_model = (src.dist_model == DistModel::Fisheye) ? DSC_DIST_FISHEYE
                                                                    : DSC_DIST_PINHOLE;
    return DSC_OK;
}

dsc_err_t dsc_get_imu_intrinsics(
    dsc_device_t *dev,
    dsc_imu_intrinsics_t *intrinsics)
{
    if(dev == nullptr || intrinsics == nullptr)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);
    const Status st = dev->state.load();
    if(st != Status::Ok && st != Status::ThreadClosed)return to_err(st);
    if(!dev->eeprom)return DSC_NOT_FOUND;

    // The IMU intrinsics are identical in every stream copy; prefer Native.
    // 各流副本里的 IMU 内参相同，优先取 Native。
    const StereoImuModel &cal = dev->stream[DSC_VFLOW_TYPE_NATIVE].enabled
                                    ? dev->stream[DSC_VFLOW_TYPE_NATIVE].cal
                                    : dev->stream[DSC_VFLOW_TYPE_RECTIFY].cal;
    const ImuIntrinsics &src = cal.imu;
    memcpy(intrinsics->accel_misalign, src.accel_misalign, sizeof(src.accel_misalign));
    memcpy(intrinsics->accel_scale,    src.accel_scale,    sizeof(src.accel_scale));
    memcpy(intrinsics->accel_bias,     src.accel_bias,     sizeof(src.accel_bias));
    intrinsics->accel_noise       = src.accel_noise;
    intrinsics->accel_random_walk = src.accel_random_walk;
    memcpy(intrinsics->gyro_misalign, src.gyro_misalign, sizeof(src.gyro_misalign));
    memcpy(intrinsics->gyro_scale,    src.gyro_scale,    sizeof(src.gyro_scale));
    memcpy(intrinsics->gyro_bias,     src.gyro_bias,     sizeof(src.gyro_bias));
    intrinsics->gyro_noise       = src.gyro_noise;
    intrinsics->gyro_random_walk = src.gyro_random_walk;
    return DSC_OK;
}

dsc_err_t dsc_get_relative_R(
    dsc_device_t *dev,
    dsc_vflow_type_t vflow_type,
    dsc_reference_frame_t from_frame,
    dsc_reference_frame_t to_frame,
    double *R)
{
    if(dev == nullptr || R == nullptr)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(vflow_type >= DSC_VFLOW_TYPE_NB || !dev->stream[vflow_type].enabled)
        return DSC_PARAM_ERROR;
    const Status st = dev->state.load();
    if(st != Status::Ok && st != Status::ThreadClosed)return to_err(st);
    if(!dev->eeprom)return DSC_NOT_FOUND;

    StereoImuModel &cal = dev->stream[vflow_type].cal;
    const auto from = frame_extrinsics(cal, from_frame);
    const auto to   = frame_extrinsics(cal, to_frame);
    if(from.first == nullptr || to.first == nullptr)return DSC_PARAM_ERROR;

    mat33_t_mul(to.first, from.first, R);   // R = R_to^T * R_from（相对旋转矩阵）
    return DSC_OK;
}

dsc_err_t dsc_get_relative_T(
    dsc_device_t *dev,
    dsc_vflow_type_t vflow_type,
    dsc_reference_frame_t from_frame,
    dsc_reference_frame_t to_frame,
    double *T)
{
    if(dev == nullptr || T == nullptr)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(vflow_type >= DSC_VFLOW_TYPE_NB || !dev->stream[vflow_type].enabled)
        return DSC_PARAM_ERROR;
    const Status st = dev->state.load();
    if(st != Status::Ok && st != Status::ThreadClosed)return to_err(st);
    if(!dev->eeprom)return DSC_NOT_FOUND;

    StereoImuModel &cal = dev->stream[vflow_type].cal;
    const auto from = frame_extrinsics(cal, from_frame);
    const auto to   = frame_extrinsics(cal, to_frame);
    if(from.first == nullptr || to.first == nullptr)return DSC_PARAM_ERROR;

    // T = R_to^T * (T_from - T_to)
    // 相对平移向量
    const double d[3] = {from.second[0] - to.second[0],
                         from.second[1] - to.second[1],
                         from.second[2] - to.second[2]};
    mat33_t_mul_vec(to.first, d, T);
    return DSC_OK;
}

dsc_err_t dsc_get_calibration(
    dsc_device_t *dev,
    dsc_vflow_type_t vflow_type,
    dsc_calibration_t *calibration)
{
    if(dev == nullptr || calibration == nullptr)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(vflow_type >= DSC_VFLOW_TYPE_NB || !dev->stream[vflow_type].enabled)
        return DSC_PARAM_ERROR;
    const Status st = dev->state.load();
    if(st != Status::Ok && st != Status::ThreadClosed)return to_err(st);
    if(!dev->eeprom)return DSC_NOT_FOUND;

    static_assert(sizeof(dsc_calibration_t) == sizeof(StereoImuModel),
                  "C calibration struct and internal StereoImuModel must be layout-compatible");
    memcpy(calibration, &dev->stream[vflow_type].cal, sizeof(*calibration));
    return DSC_OK;
}

dsc_err_t dsc_convert_calibration(
    dsc_device_t *dev,
    dsc_vflow_type_t vflow_type,
    dsc_reference_frame_t ref_frame,
    const double ref_R[9],
    const double ref_T[3])
{
    if(dev == nullptr || ref_R == nullptr || ref_T == nullptr)return DSC_PARAM_ERROR;
    std::lock_guard<std::mutex> lock(dev->mtx);
    if(vflow_type >= DSC_VFLOW_TYPE_NB || !dev->stream[vflow_type].enabled)
        return DSC_PARAM_ERROR;
    const Status st = dev->state.load();
    if(st != Status::Ok && st != Status::ThreadClosed)return to_err(st);
    if(!dev->eeprom)return DSC_NOT_FOUND;

    StereoImuModel &cal = dev->stream[vflow_type].cal;
    const auto anchor = frame_extrinsics(cal, ref_frame);
    if(anchor.first == nullptr)return DSC_PARAM_ERROR;

    // Map the old reference frame to the new one so the anchor takes (ref_R, ref_T).
    // Apply the same transform to every sensor to preserve their relative poses.
    // 将旧参考系变换到新参考系，使锚点外参等于 (ref_R, ref_T)。
    // 所有传感器应用同一变换，彼此的相对位姿不变。
    double GR[9], GT[3], tmp[3];
    mat33_mul_t(ref_R, anchor.first, GR);
    mat33_mul_vec(GR, anchor.second, tmp);
    for(int i = 0; i < 3; i++)GT[i] = ref_T[i] - tmp[i];

    double *all_R[3] = {cal.cam_right_R, cal.cam_left_R, cal.imu_R};
    double *all_T[3] = {cal.cam_right_T, cal.cam_left_T, cal.imu_T};
    for(int k = 0; k < 3; k++){
        double R2[9], T2[3];
        mat33_mul(GR, all_R[k], R2);
        mat33_mul_vec(GR, all_T[k], T2);
        for(int i = 0; i < 3; i++)T2[i] += GT[i];
        memcpy(all_R[k], R2, sizeof(R2));
        memcpy(all_T[k], T2, sizeof(T2));
    }
    return DSC_OK;
}

const char *dsc_get_eeprom_name(
    dsc_device_t *dev)
{
    if(dev == nullptr || !dev->eeprom)return nullptr;
    std::lock_guard<std::mutex> lock(dev->mtx);
    return dev->eeprom->name();
}

const char *dsc_get_eeprom_info(
    dsc_device_t *dev)
{
    if(dev == nullptr || !dev->eeprom)return nullptr;
    std::lock_guard<std::mutex> lock(dev->mtx);
    return dev->eeprom->info();
}

} // extern "C"
