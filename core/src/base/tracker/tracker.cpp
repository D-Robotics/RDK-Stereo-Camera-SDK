/**
 * @file tracker.cpp
 * @brief TimestampTracker implementation: handshake state machine and phase alignment.
 * @brief 时间戳跟踪器实现：握手状态机与相位对齐。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "base/tracker/tracker.hpp"
#include <cstdio>

namespace dsc {
namespace base {

TimestampTracker::TimestampTracker(uint32_t master_cycle_ns, uint32_t sample_period_ns)
    : master_cycle_ns_(master_cycle_ns),
      sample_period_ns_(sample_period_ns),
      pi_controller_(0.2, 0.0, 0.0)
{}

// The first master timestamp doubles as the phase reference: it is kept as first_ns and
// stays the "previous anchor edge" until a real anchor arrives.
// 第一个主时间戳同时作为相位参考：它被记为 first_ns，并在真正的锚点到来之前
// 一直充当“上一锚点边沿”。
void TimestampTracker::update_master_timestamp_ns(
    uint64_t timestamp_ns)
{
    if(master_.first_ts_ns == 0)master_.first_ts_ns = timestamp_ns;
    master_.last_ts_ns = timestamp_ns;
}

uint64_t TimestampTracker::get_slave_timestamp(bool is_fsync, uint64_t *trig_fsync_dt_ns)
{
    // Discard every packet until the first fsync appears; record dt when it does
    // 首个 fsync 出现前丢弃所有包，首个 fsync 出现时记录 dt。
    if(slave_.first_trig_fsync_dt_ns == UINT64_MAX && is_fsync)
        slave_.first_trig_fsync_dt_ns = *trig_fsync_dt_ns;
    if(slave_.first_trig_fsync_dt_ns == UINT64_MAX)return 0;

    ++slave_.sample_count;


    // Normal computation only starts from the first fsync after the master clock is valid
    // 主时钟有效后的第一个 fsync 开始才有正常的计算逻辑。
    if(master_.first_ts_ns == 0)return 0;

    // FSYNC frame: compute the correct timestamp of this frame first, then update dt
    // fsync 帧：先计算本帧正确时间戳，再更新 dt。
    if(is_fsync){
        // Logic under the first fsync
        // 首个 fsync 下的逻辑。
        if(slave_.last_fsync_ts_ns == 0){
            --slave_.sample_count;

            // The anchor is placed on the IMU's own time: the trigger edge of the first
            // frame, plus the samples counted since the first sync packet, plus that
            // packet's offset from its edge. Nothing here assumes a frame period. A
            // trigger interval that came out longer or shorter holds just that many more
            // or fewer samples, which is the interval's true length on the IMU; one frame
            // period per sync packet would displace every stamp that follows.
            // 锚点按 IMU 自身的时间安放：第一帧的触发沿，加上自首个同步包以来数到的采样数乘以
            // 采样间隔，再加上首个同步包离其触发沿的偏移。这里不假设帧周期。触发间隔变长或变短时，
            // 其中恰好多出或少掉相应的采样数，这就是该间隔在 IMU 上的真实长度；若按每个同步包
            // 一个帧周期计算，之后的每个时间戳都会跟着偏掉。
            uint64_t ts_ns = master_.first_ts_ns
                           + static_cast<uint64_t>(slave_.sample_count) * sample_period_ns_
                           + slave_.first_trig_fsync_dt_ns;

            // The slave period starts from the configured sample interval: dividing one
            // frame period by the samples of a longer interval would leave the time base
            // short for the rest of the run. The frames that follow measure the period.
            // slave 周期从配置的采样间隔起步：用一个帧周期除以更长区间里的采样数，会让时间基准在
            // 之后的整次运行中都偏短。周期由随后的各个帧实测得到。
            slave_.period_ns = sample_period_ns_;

            // Update the state
            // 更新状态。
            slave_.last_ts_ns = ts_ns;
            slave_.last_fsync_ts_ns = ts_ns;
            slave_.last_trig_fsync_dt_ns = *trig_fsync_dt_ns;
            slave_.sample_count = 0;

            return ts_ns;
        }
        // Logic under subsequent fsyncs
        // 后续 fsync 下的逻辑。
        else{
            // Compute the current timestamp
            // 计算当前时间戳。
            uint64_t trigger_ts_ns = slave_.last_fsync_ts_ns - slave_.last_trig_fsync_dt_ns + master_cycle_ns_;

            // Correct to the newest master clock phase within one period
            // 周期内矫正到最新主时钟相位。
            uint64_t tmp_trigger_ts_ns = master_.last_ts_ns;
            while(tmp_trigger_ts_ns < trigger_ts_ns - master_cycle_ns_ / 2)tmp_trigger_ts_ns += master_cycle_ns_;
            while(tmp_trigger_ts_ns > trigger_ts_ns + master_cycle_ns_ / 2)tmp_trigger_ts_ns -= master_cycle_ns_;
            uint64_t ts_ns = tmp_trigger_ts_ns + *trig_fsync_dt_ns;

            // Period error = measured period - current period
            // 周期误差 = 实测周期 - 当前周期。
            if(slave_.sample_count > 0){
                const int64_t anchor_ns = ts_ns;
                const int64_t previous_anchor_ns = slave_.last_fsync_ts_ns;
                const int64_t period_ns = slave_.period_ns;
                const int64_t measured_ns = (anchor_ns - previous_anchor_ns) / slave_.sample_count;
                const auto correction_ns = static_cast<int64_t>(
                    pi_controller_.update(measured_ns - period_ns, 1.0));
                // Reject a single-cycle period correction above 5%.
                // 单周期周期校正超过 5% 时拒绝本次校正。
                if(correction_ns <= period_ns / 20 && correction_ns >= -(period_ns / 20))
                    slave_.period_ns = static_cast<uint32_t>(period_ns + correction_ns);
            }

            // Update the state
            // 更新状态。
            slave_.last_ts_ns += slave_.period_ns;
            slave_.last_fsync_ts_ns = slave_.last_ts_ns;
            slave_.last_trig_fsync_dt_ns = *trig_fsync_dt_ns;
            slave_.sample_count = 0;

            return slave_.last_ts_ns;
        }
    }
    // Ordinary frame
    // 普通帧。
    else{
        slave_.last_ts_ns += slave_.period_ns;
        return slave_.last_ts_ns;
    }

    return 0;
}

} // namespace base
} // namespace dsc
