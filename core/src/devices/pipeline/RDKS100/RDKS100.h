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
 * eeprom_addr is the detected hardware EEPROM I2C address, or 0 when there is none.
 * tuning_file is borrowed for this call only; NULL selects "disable".
 * eeprom_addr 为探测到的硬件 EEPROM I2C 地址；没有时为 0。
 * tuning_file 仅在本次调用中借用；传 NULL 则使用 "disable"。
 */
int camera_open(
    camera_handle_t *cam_fd,
    uint8_t i2c_addr,
    uint32_t width, uint32_t height, uint32_t fps,
    uint32_t line_length, uint32_t frame_length,
    uint16_t mipiclk, uint16_t settle, uint16_t mclk,
    uint8_t eeprom_addr, const char *tuning_file);

int vin_open(
    hbn_vnode_handle_t *vin,
    int mipi_rx,
    uint32_t width, uint32_t height, uint32_t fps);

/**
 * ISP outputs one NV12 stream online to YNR (channel 1); nothing goes to DDR.
 * ISP 只向 YNR 输出一路在线 NV12 流，不向 DDR 输出。
 */
int isp_open(
    hbn_vnode_handle_t *isp,
    uint32_t width, uint32_t height,
    uint32_t hw_id, uint32_t slot_id, uint32_t fps);

/**
 * YNR sits online between ISP and PYM, using the ISP slot.
 * YNR 在线串接在 ISP 与 PYM 之间，使用 ISP 的 slot。
 */
int ynr_open(
    hbn_vnode_handle_t *ynr,
    uint32_t width, uint32_t height,
    uint32_t hw_id, uint32_t slot_id);

/**
 * One PYM output group: a window (region at start_x/start_y) of one pyramid
 * layer scaled to out_w x out_h. sel=0 selects the source layer, sel=1 selects
 * a pyramid layer (layer 0 = 1/2, 1 = 1/4, 2 = 1/8, 3 = 1/16). The output region
 * to output size ratio must stay within [1, 2) on both axes.
 * 单个 PYM 输出组：某一金字塔层内 start_x/start_y 处的区域缩放到 out_w x out_h。
 * sel=0 选源层；sel=1 选金字塔层（layer 0=1/2，1=1/4，2=1/8，3=1/16）。
 * 区域与输出的比例两轴都须在 [1, 2) 内。
 */
typedef struct {
    uint32_t out_w, out_h;
    uint32_t region_w, region_h;
    uint32_t start_x, start_y;
    uint32_t sel, layer;
} pym_plan_t;

/**
 * One PYM node with up to two output groups from the same input. A zeroed
 * group disables that group. With m2m != 0 the node runs in M2M mode and is fed
 * by hbn_vnode_sendframe(); otherwise it runs in manual online mode inside the
 * camera flow. The PYM output channel is 0; both groups come from its group.
 * 一个 PYM 节点从同一输入产出最多两组输出，全零组表示不启用。
 * m2m 非零时以 M2M 模式运行，由 hbn_vnode_sendframe() 喂帧；否则在相机 flow 内
 * 以在线手动模式运行。PYM 输出通道为 0，两组都在同一输出组里。
 */
int pym_open(
    hbn_vnode_handle_t *pym,
    uint32_t in_w, uint32_t in_h,
    const pym_plan_t *group0,
    const pym_plan_t *group1,
    uint32_t hw_id, uint32_t slot_id, int m2m);

/**
 * map must have grid_w * grid_h points with the driver point_t layout (double x, y).
 * RemapPoint is cast to point_t without a compile-time layout check.
 * map 必须包含 grid_w * grid_h 个点，布局须与驱动的 point_t（double x, y）一致。
 * RemapPoint 直接转为 point_t，编译时不检查布局。
 */
int gdc_open(
    hbn_vnode_handle_t *gdc,
    hb_mem_common_buf_t *gdc_bin,
    const void *map, uint32_t in_w, uint32_t in_h,
    uint32_t grid_w, uint32_t grid_h);

/**
 * Main camera flow: VIN -> ISP (online) -> YNR (online) -> PYM1 (online).
 * PYM1 only produces the source-resolution group; the streams are split in
 * user space by sending that frame to the post PYMs.
 * 相机主 flow：VIN -> ISP（在线）-> YNR（在线）-> PYM1（在线）。
 * PYM1 只输出源分辨率那一组；双流在用户态把这一帧分别回灌给后级 PYM。
 */
int vflow_build_main(hbn_vflow_handle_t *vflow, camera_handle_t cam_fd,
                     hbn_vnode_handle_t vin, hbn_vnode_handle_t isp,
                     hbn_vnode_handle_t ynr, hbn_vnode_handle_t pym1);

/**
 * Post flow: one M2M PYM, optionally bound to the GDC of that stream. With
 * gdc == 0 the PYM group is fetched directly by the CPU.
 * 后级 flow：一个 M2M PYM，可选择绑定该路的 GDC；gdc 为零时由 CPU 直接取 PYM 组。
 */
int vflow_build_post(hbn_vflow_handle_t *vflow,
                     hbn_vnode_handle_t pym, hbn_vnode_handle_t gdc);

/**
 * The flow owns registered vnodes. Keep gdc_bin alive until the flow is destroyed.
 * 已注册的 vnode 归 flow 所有；gdc_bin 须保留到 flow 销毁后。
 */
void teardown_cam(hbn_vflow_handle_t vflow, camera_handle_t cam_fd);

void teardown_flow(hbn_vflow_handle_t vflow);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* DSC_PIPELINE_RDKS100_H */
