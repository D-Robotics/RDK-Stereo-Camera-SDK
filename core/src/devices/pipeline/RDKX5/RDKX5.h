/**
 * @file RDKX5.h
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#ifndef DSC_PIPELINE_RDKX5_H
#define DSC_PIPELINE_RDKX5_H

#include <stdint.h>
#include <stddef.h>

#include <hbn_api.h>
#include <hb_mem_mgr.h>
#include <cam_def.h>
#include <vin_cfg.h>
#include <isp_cfg.h>
#include <vse_cfg.h>
#include <gdc_cfg.h>
#include <hb_camera_interface.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Reset via sysfs without switching power. A negative GPIO is a no-op.
 * Nonzero on pulses 1 -> 0 -> 1 with 30 ms after each level; zero pulls low without waiting.
 * Returns -1 if the GPIO value file cannot be opened; otherwise 0.
 * 通过 sysfs 复位，不切断供电。GPIO 编号为负时不操作。
 * on 非零时按 1 -> 0 -> 1 输出，每级保持 30 ms；为零时拉低，不等待。
 * GPIO 的 value 文件打不开时返回 -1，否则返回 0。
 */
int sensor_power(int gpio, int on);

/* Use the probed I2C address. Timing is in pixel clocks per line and lines per frame.
 * Link parameters pass through unchanged. The borrowed tuning path is copied; NULL passes "disable".
 * eeprom_addr is the detected hardware EEPROM I2C address, or 0 when there is none.
 * 使用探测到的 I2C 地址。行长以像素时钟计，帧长以行计。
 * 链路参数原样传给驱动。调校路径只借用并复制；NULL 时传入 "disable"。
 * eeprom_addr 为探测到的硬件 EEPROM I2C 地址；没有时为 0。
 */
int camera_open(
    camera_handle_t *cam_fd,
    uint8_t i2c_addr,
    uint32_t width, uint32_t height, uint32_t fps,
    uint32_t line_length, uint32_t frame_length,
    uint16_t mipiclk, uint16_t settle, uint16_t mclk,
    uint8_t eeprom_addr, const char *tuning_file);

/* Use the wired MIPI RX. VIN writes to DDR (no ISP fly-by) and timestamps IPI VSYNC and triggers.
 * grid_latency_us >= 0 enables the PTP 100 ms grid phase lock: the offset is re-derived from the
 * set_attr anchor stamp so the exposure start lands on grid_phase_us of the grid; negative keeps
 * the legacy centering formula.
 * For VIN, ISP, VSE and GDC, an open failure clears the handle; a later failure can leave it set.
 * 使用传感器接入的 MIPI RX。VIN 写入 DDR（不走 ISP fly-by），并记录 IPI VSYNC 和触发时间戳。
 * grid_latency_us ≥ 0 时启用 PTP 100ms 网格锁相：以 set_attr 锚点时刻重推 offset，使曝光起点
 * 落在网格的 grid_phase_us 相位；为负时保持原居中公式。
 * VIN、ISP、VSE 和 GDC 打开失败时将句柄清零；后续配置失败时句柄可能仍非零。
 */
int vin_open(
    hbn_vnode_handle_t *vin,
    int mipi_rx,
    uint32_t width, uint32_t height, uint32_t fps, uint32_t vin_chn,
    int64_t grid_phase_us, int64_t grid_latency_us);

/* P0/C2 servo accessors: rx0 set_attr stamp mod 100 ms (µs) and the grid correction
   applied at the last open. P0/C2 伺服访问器：rx0 的 set_attr 时刻（模 100ms，µs）
   与最近一次 open 施加的 grid 修正量。 */
long long vin_last_setattr_mod_rx0_us(void);
long long vin_last_grid_adj_rx0_us(void);
/* Full (unreduced) rx0 set_attr wall stamp in µs, for the boot-epoch-to-wall
   conversion of frame latches. rx0 set_attr 完整墙上时刻（µs），用于帧门闩
   开机纪元→墙上的换算。 */
long long vin_last_setattr_full_rx0_us(void);

/* Offline ISP: read RAW10 from DDR and write main frames as 8-bit NV12.
 * ISP 离线处理：从 DDR 读取 RAW10，主帧以 8 位 NV12 输出。
 */
int isp_open(
    hbn_vnode_handle_t *isp,
    uint32_t width, uint32_t height, uint32_t isp_chn);

/* One VSE input feeds up to six output channels; each enabled channel scales to its own size.
 * A zero enable leaves that channel untouched.
 * 一个 VSE 输入最多可输出六路；每个启用的通道缩放到各自尺寸，enable 为 0 的通道不配置。
 */
int vse_open(hbn_vnode_handle_t *vse, uint32_t in_w, uint32_t in_h,
             uint32_t ch0_en, uint32_t ch0_w, uint32_t ch0_h,
             uint32_t ch1_en, uint32_t ch1_w, uint32_t ch1_h,
             uint32_t ch2_en, uint32_t ch2_w, uint32_t ch2_h,
             uint32_t ch3_en, uint32_t ch3_w, uint32_t ch3_h,
             uint32_t ch4_en, uint32_t ch4_w, uint32_t ch4_h,
             uint32_t ch5_en, uint32_t ch5_w, uint32_t ch5_h);

/* Borrow a grid in actual GDC input coordinates with rotation already applied.
 * The half-pixel sampling offset and upper-edge clamp are applied to a copy.
 * Once allocated, gdc_bin belongs to the caller even on error; keep it until teardown_cam().
 * 借用已应用旋转、对应 GDC 实际输入图的网格；在副本上补偿半像素并钳位上界。
 * gdc_bin 分配后归调用方所有，即使后续失败也要保留到 teardown_cam() 释放。
 */
int gdc_open(
    hbn_vnode_handle_t *gdc,
    hb_mem_common_buf_t *gdc_bin,
    const point_t *map, uint32_t in_w, uint32_t in_h,
    uint32_t grid_w, uint32_t grid_h, uint32_t gdc_chn);

/* Build one eye: VIN -> ISP -> one VSE with two output channels, each optionally through GDC.
 * A zero GDC handle takes that branch straight from its VSE channel.
 * Output node and channel are written only on success.
 * 构建单目链路：VIN -> ISP -> 一个双输出 VSE，每路可再经过 GDC。
 * GDC 句柄为零的分支直接从其 VSE 通道取帧。仅在成功时写入取帧节点和通道。
 */
int vflow_build(
    hbn_vflow_handle_t *vflow,
    camera_handle_t cam_fd,
    hbn_vnode_handle_t vin, uint32_t vin_chn,
    hbn_vnode_handle_t isp, uint32_t isp_chn,
    hbn_vnode_handle_t vse,
    uint32_t native_vse_chn, hbn_vnode_handle_t native_gdc, uint32_t native_gdc_chn,
    hbn_vnode_handle_t *native_out_node, uint32_t *native_out_chn,
    uint32_t rectify_vse_chn, hbn_vnode_handle_t rectify_gdc, uint32_t rectify_gdc_chn,
    hbn_vnode_handle_t *rectify_out_node, uint32_t *rectify_out_chn);

/* Destroying the flow releases its added nodes; the camera handle is destroyed after.
 * The caller frees GDC buffers and resets GPIO.
 * 销毁 flow 时释放已加入的节点，随后销毁相机句柄；GDC 缓冲区和 GPIO 复位由调用方处理。
 */
void teardown_cam(hbn_vflow_handle_t vflow, camera_handle_t cam_fd);

#ifdef __cplusplus
}
#endif

#endif
