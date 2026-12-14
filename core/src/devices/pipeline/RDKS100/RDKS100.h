/**
 * @file RDKS100.h
 * Return handles and buffers to the caller even if a later setup step fails.
 * In that case, the caller must still clean up any acquired resources.
 * 后续配置失败时，已取得的句柄和缓冲区仍会返回，由调用方清理。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#ifndef DSC_PIPELINE_RDKS100_H
#define DSC_PIPELINE_RDKS100_H

#include <stdint.h>
#include <stddef.h>

#include <hb_mem_mgr.h>
#include <hb_camera_interface.h>
#include <hbn_vpf_interface.h>
#include <hbn_vin_cfg.h>
#include <hbn_isp_cfg.h>
#include <hb_comm_isp.h>
#include <hbn_pym_cfg.h>
#include <hb_gdc_cfg.h>
/* gdc_bin_cfg.h and hb_gdc_data_info.h share guard HB_GDC_DATA_INFO_H_
 * and define the same types; include only one.
 * gdc_bin_cfg.h 和 hb_gdc_data_info.h 共用 HB_GDC_DATA_INFO_H_，
 * 类型定义也相同，只需引入其中一个。 */
#include <gdc_bin_cfg.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Driver magicNumber comes from hobot_mipi_cam (vp_sensors.h), not the driver headers.
 * 驱动要求的 magicNumber 取自 hobot_mipi_cam 的 vp_sensors.h，而非驱动头文件。
 */
#define DSC_S100_MAGIC_NUMBER 0x12345678u

/**
 * A negative GPIO is a no-op. Otherwise, on pulses reset 1 -> 0 -> 1 with
 * 30 ms per step; off holds reset low without cutting power.
 * GPIO 为负时不操作。否则，on 以 1 -> 0 -> 1 复位，每步 30 ms；
 * off 将复位引脚拉低，不切断供电。
 */
int sensor_power(int gpio, int on);

/**
 * tuning_file is borrowed for this call only; NULL selects "disable".
 * tuning_file 仅在本次调用中借用；传 NULL 则使用 "disable"。
 */
int camera_open(
    camera_handle_t *cam_fd,
    uint8_t i2c_addr,
    uint32_t width, uint32_t height, uint32_t fps,
    uint32_t line_length, uint32_t frame_length,
    uint16_t mipiclk, uint16_t settle, uint16_t mclk,
    const char *tuning_file);

int vin_open(
    hbn_vnode_handle_t *vin,
    int mipi_rx,
    uint32_t width, uint32_t height, uint32_t fps);

/**
 * online selects the online output to YNR (ISP channel 1); ddr enables the
 * ISP DDR output (channel 0) fetched by the native stream. Starting the YNR
 * chain needs online; the native stream needs ddr.
 * online 选择送往 YNR 的在线输出（ISP 通道 1）；ddr 启用原生流取帧的 ISP DDR
 * 输出（通道 0）。YNR 通路需要 online，原生流需要 ddr。
 */
int isp_open(
    hbn_vnode_handle_t *isp,
    uint32_t width, uint32_t height,
    uint32_t hw_id, uint32_t slot_id, uint32_t fps,
    int online, int ddr);

/**
 * YNR node between ISP and PYM; 2D and 3D noise reduction are enabled and the
 * input streams on from the ISP online channel.
 * ISP 与 PYM 之间的 YNR 节点；启用 2D/3D 去噪，输入来自 ISP 在线通道。
 */
int ynr_open(
    hbn_vnode_handle_t *ynr,
    uint32_t width, uint32_t height,
    uint32_t hw_id, uint32_t slot_id);

/**
 * Return 0 if the aspect-ratio crop divides exactly, -1 if it would truncate.
 * 按宽高比裁剪时，尺寸能整除则返回 0，否则返回 -1。
 */
int roi_ratio_exact(uint32_t in_w, uint32_t in_h,
                    uint32_t out_w, uint32_t out_h);

/**
 * Rectangle in input pixel coordinates.
 * 输入图像像素坐标系中的矩形。
 */
typedef struct {
    uint32_t x;
    uint32_t y;
    uint32_t w;
    uint32_t h;
} dsc_rect_t;

/**
 * Centered crop with the output aspect ratio. Check roi_ratio_exact() before use.
 * 按输出宽高比居中裁剪。使用前先用 roi_ratio_exact() 检查能否整除。
 */
dsc_rect_t aspect_roi(uint32_t in_w, uint32_t in_h,
                        uint32_t out_w, uint32_t out_h);

/**
 * One PYM node with a single output channel. The output is a scaled centered
 * crop of one pyramid layer; the region-to-output ratio must stay within
 * (1/2, 1] and the width must be 16-byte aligned.
 * 一个 PYM 节点只有一路输出，输出为某一金字塔层的居中裁剪缩放结果；
 * 区域与输出的比例须在 (1/2, 1] 内，宽度须按 16 字节对齐。
 */
int pym_open(
    hbn_vnode_handle_t *pym,
    uint32_t in_w, uint32_t in_h,
    uint32_t out_w, uint32_t out_h,
    uint32_t hw_id, uint32_t slot_id);

/**
 * map must have grid_w * grid_h points with the driver point_t layout (double x, y).
 * RemapPoint is cast to point_t without a compile-time layout check.
 * The map points into the GDC input, before its half-pixel offset and upper clamp.
 * map 必须包含 grid_w * grid_h 个点，布局须与驱动的 point_t（double x, y）一致。
 * RemapPoint 直接转为 point_t，编译时不检查布局。点坐标对应 GDC 实际输入，
 * 不含半像素补偿和上界钳位。
 */
int gdc_open(
    hbn_vnode_handle_t *gdc,
    hb_mem_common_buf_t *gdc_bin,
    const void *map, uint32_t in_w, uint32_t in_h,
    uint32_t grid_w, uint32_t grid_h);

/**
 * Build one eye. Native frames are read from the ISP DDR output (channel 0).
 * With a nonzero gdc, the rectify chain is VIN -> ISP (online) -> YNR (online)
 * -> PYM -> GDC, and GDC is the rectify output; with gdc == 0 that chain is
 * skipped.
 * 构建单目链路。原生帧从 ISP 的 DDR 输出（通道 0）读取。gdc 非零时，矫正链路为
 * VIN -> ISP（在线）-> YNR（在线）-> PYM -> GDC，GDC 即矫正输出；gdc 为零时
 * 不创建该链路。
 */
int vflow_build(hbn_vflow_handle_t *vflow, camera_handle_t cam_fd,
                hbn_vnode_handle_t vin, hbn_vnode_handle_t isp,
                hbn_vnode_handle_t ynr, hbn_vnode_handle_t pym,
                hbn_vnode_handle_t gdc);

/**
 * Destroying the flow releases its added nodes; the camera handle is destroyed after.
 * The caller frees GDC buffers and resets GPIO.
 * 销毁 flow 时释放已加入的节点，随后销毁相机句柄；GDC 缓冲区和 GPIO 复位由调用方处理。
 */
void teardown_cam(hbn_vflow_handle_t vflow, camera_handle_t cam_fd);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* DSC_PIPELINE_RDKS100_H */
