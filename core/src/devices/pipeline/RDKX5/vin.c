/**
 * @file vin.c
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "RDKX5.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* P0/C2: stash the rx0 set_attr stamp mod 100 ms and the applied grid correction
   so the in-process servo in init() can calibrate the per-boot anchor latency L.
   P0/C2：暂存 rx0 的 set_attr 时刻（模 100ms）与已施加的 grid 修正，供 init()
   内进程内伺服校准逐次开机的锚延迟 L。 */
static long long g_vin_setattr_mod_rx0 = -1;
static long long g_vin_grid_adj_rx0 = 0;
/* Full (unreduced) set_attr wall stamp of the same instant, so init() can
   convert the boot-epoch frame latches to PTP wall stamps. */
/* 同一时刻完整（未取模）的 set_attr 墙上时刻，供 init() 把开机纪元帧门闩
   换算成 PTP 墙上戳。 */
static long long g_vin_setattr_full_rx0 = -1;
long long vin_last_setattr_mod_rx0_us(void){ return g_vin_setattr_mod_rx0; }
long long vin_last_grid_adj_rx0_us(void){ return g_vin_grid_adj_rx0; }
long long vin_last_setattr_full_rx0_us(void){ return g_vin_setattr_full_rx0; }

/* Apply the full vin attribute set (node attr + ichn/ochn + buffer pool) to an
   OPEN vin handle, freshly opened by vin_open. 把全套 vin 属性（节点属性 +
   ichn/ochn + 缓冲池）施加到 vin_open 刚打开的 vin 句柄上。 */
static int vin_apply_attrs(hbn_vnode_handle_t vin, int mipi_rx,
                           uint32_t width, uint32_t height, uint32_t fps,
                           uint32_t vin_chn, int64_t grid_phase_us,
                           int64_t grid_latency_us)
{
    /* Use whole-microsecond periods to match the IMU FSYNC tracker. The phase centers
       the 1 ms pulse and accounts for rounding, so the 1 Hz retrigger falls between
       pulses and preserves the requested count. Encode period and pulse width
       minus one, and phase plus one.
       周期取整微秒，与 IMU FSYNC 跟踪器一致。相位将 1 ms 脉冲居中并补偿取整余量，
       让每秒一次的重触发落在脉冲之间，保持设定的脉冲数。驱动用周期和脉宽减一、
       相位加一的值配置 period、duty 和 offset。 */
    const uint32_t pulse_period_us = 1000000U / fps;
    const uint32_t high_us = 1000U;
    const uint32_t remainder_us = 1000000U - pulse_period_us * fps;
    uint32_t phase_us = remainder_us + (pulse_period_us - high_us) / 2U;

    /* fps=10 lands on a whole-microsecond grid (remainder 0): shift the centered phase
       by the measured published-stamp residual (26.776 ms, test5_r0) so the exposure stamp
       falls back onto the PTP second grid. fps=30 and other fractional periods keep the
       legacy centering formula. Retune: subtract the per-boot residual from the new build.
       fps=10 是整微秒整除网格（remainder 0）：把居中相位减去板端实测发布戳残差
       26.776 ms（test5_r0），让曝光戳落回 PTP 秒格点。30 fps 等非整除帧率保持原
       居中公式。重校：新固件实测残差后再微调此常数。 */
    const uint32_t grid_shift_us = 26776U;
    if(remainder_us == 0U && phase_us > grid_shift_us)phase_us -= grid_shift_us;

    const uint32_t period_us = pulse_period_us - 1U;
    uint32_t offset_us = phase_us + 1U;

    vin_ichn_attr_t ichn = {
        .width = width,
        .height = height,
        .format = 0x2B,
    };

    vin_ochn_attr_t ochn = {
        .ddr_en = 1,
        .ochn_attr_type = VIN_BASIC_ATTR,
        .vin_basic_attr = {
            .format = 0x2B,
            .wstride = width * 2,   /* DDR RAW10 uses 2 bytes per pixel. DDR 中的 RAW10 每像素占 2 字节。 */
        },
    };

    /* The vin handle is already open (opened by vin_open). 句柄已由 vin_open 打开。 */

    /* Stamp the set_attr anchor unconditionally: the in-process servo calibrates
       the anchor latency L from it even for opens made without a correction.
       set_attr 锚点无条件打点：进程内伺服即使对无修正开流也以此为锚校准 L。 */
    if(mipi_rx == 0){
        struct timespec rt;
        clock_gettime(CLOCK_REALTIME, &rt);
        g_vin_setattr_full_rx0 = (long long)rt.tv_sec * 1000000LL +
                                 (long long)(rt.tv_nsec / 1000);
        g_vin_setattr_mod_rx0 = g_vin_setattr_full_rx0 % 100000LL;
    }

    /* P0/C2: phase lock onto the PTP 100 ms grid. Stamp right before set_attr
       (the measured anchor) and re-derive the offset so the exposure-start phase
       lands on the target: phi = (setattr mod 100 ms) + L + adj, adj is the
       correction, and L (grid_latency_us) is the per-boot set_attr -> exposure
       latency calibrated by init() across its open attempts. Negative latency
       keeps the legacy centering formula.
       P0/C2：锁相到 PTP 100ms 网格。在 set_attr（实测锚点）前一刻打点，重推
       offset 使曝光起点相位落靶：φ = (setattr mod 100ms) + L + adj，adj 为修正
       量，L（grid_latency_us）是逐次开机的 set_attr→曝光延迟，由 init() 在多次
       开流中校准。延迟为负走原居中公式。 */
    if(grid_latency_us >= 0){
        struct timespec rt;
        clock_gettime(CLOCK_REALTIME, &rt);
        const long long now_us = (long long)rt.tv_sec * 1000000LL +
                                 (long long)(rt.tv_nsec / 1000);
        const long long sm = now_us % 100000LL;
        const long long target = (grid_phase_us % 100000LL + 100000LL) % 100000LL;
        long long adj = ((target - grid_latency_us - sm) % 100000LL + 100000LL) % 100000LL;
        /* Stay inside the valid phase domain; outside it the uint32 arithmetic
           wraps and set_attr fails with zero frames. The mod-derived adj is in
           [0, 99999]: wrap the values above the upper bound back one period
           (their negative representation, equally valid), then clamp the 2-us
           boundary gap to the nearest domain edge -- a second wrap here would
           ping-pong forever on adj == 77275. 相位须留在有效域内；越界时 uint32
           回绕会导致 set_attr 失败、零帧。mod 得到的 adj ∈ [0, 99999]：上限以上
           的值先回绕一周取负表示（等价相位），再把边界 2µs 的洞夹紧到域边——
           此处若再回绕一次，adj==77275 会无限乒乓挂死。 */
        if(adj > 77274LL)adj -= 100000LL;
        if(adj < -22724LL)adj = -22724LL;
        phase_us = (uint32_t)((long)phase_us + adj);
        offset_us = phase_us + 1U;
        if(mipi_rx == 0)
            g_vin_grid_adj_rx0 = adj;
        /* predict = (setattr_mod + latency + adj) mod 100ms, the servo's
           landing-phase invariant: it must always equal the 250us target;
           anything else means the anchor law and the LPWM write disagree. */
        const long long predict = ((sm + (long long)grid_latency_us + adj) % 100000LL +
                                   100000LL) % 100000LL;
        printf("[grid-lock] rx%d set_attr latency=%lldus setattr_mod=%lldus"
               " adj=%lldus offset=%uus predict=%lldus\n",
               mipi_rx, (long long)grid_latency_us, sm, adj,
               (unsigned)offset_us, predict);
        fflush(stdout);
    }

    vin_node_attr_t node = {
        .cim_attr = {
            .mipi_rx = (uint32_t)mipi_rx,
            .vc_index = 0,
            .ipi_channel = 1,
            .cim_isp_flyby = 0,
            .func = {
                .enable_frame_id = 1,
                .set_init_frame_id = 0,
                .hdr_mode = NOT_HDR,
                .time_stamp_en = 1,
                .time_stamp_mode = TS_IPI_VSYNC | TS_IPI_TRIGGER,
                .ts_src = (uint32_t)((mipi_rx == 0) ? 5 : 6),   /* RX timestamp source: 0 -> 5, otherwise 6. 接收端时间戳源：RX 0 用 5，其余用 6。 */
            },
        },
        /* All four LPWM channels share timing; board routing selects camera and IMU FSYNC outputs.
           四路 LPWM 时序相同，由板级布线决定哪些输出接相机和 IMU FSYNC。 */
        .lpwm_attr = {
            .enable = 1,
            .lpwm_chn_attr = {
                [0] = { .trigger_source = 0, .trigger_mode = 0, .period = period_us,
                        .offset = offset_us, .duty_time = 999, .threshold = 0, .adjust_step = 0 },
                [1] = { .trigger_source = 0, .trigger_mode = 0, .period = period_us,
                        .offset = offset_us, .duty_time = 999, .threshold = 0, .adjust_step = 0 },
                [2] = { .trigger_source = 0, .trigger_mode = 0, .period = period_us,
                        .offset = offset_us, .duty_time = 999, .threshold = 0, .adjust_step = 0 },
                [3] = { .trigger_source = 0, .trigger_mode = 0, .period = period_us,
                        .offset = offset_us, .duty_time = 999, .threshold = 0, .adjust_step = 0 },
            },
        },
    };

    if (hbn_vnode_set_attr(vin, &node) != 0 ||
        hbn_vnode_set_ichn_attr(vin, 0, &ichn) != 0 ||
        hbn_vnode_set_ochn_attr(vin, vin_chn, &ochn) != 0)
        return -1;

    hbn_buf_alloc_attr_t alloc = {
        .buffers_num = 3,        /* Driver-owned capture buffers. 采集缓冲区归驱动管理。 */
        .is_contig = 1,
        .flags = HB_MEM_USAGE_CPU_READ_OFTEN |
                 HB_MEM_USAGE_CPU_WRITE_OFTEN |
                 HB_MEM_USAGE_CACHED,
    };
    if (hbn_vnode_set_ochn_buf_attr(vin, vin_chn, &alloc) != 0)
        return -1;
    return 0;
}

int vin_open(hbn_vnode_handle_t *vin, int mipi_rx,
             uint32_t width, uint32_t height, uint32_t fps, uint32_t vin_chn,
             int64_t grid_phase_us, int64_t grid_latency_us)
{
    if (hbn_vnode_open(HB_VIN, (uint32_t)mipi_rx, AUTO_ALLOC_ID, vin) != 0) {
        *vin = 0;
        return -1;
    }
    return vin_apply_attrs(*vin, mipi_rx, width, height, fps, vin_chn,
                           grid_phase_us, grid_latency_us);
}
