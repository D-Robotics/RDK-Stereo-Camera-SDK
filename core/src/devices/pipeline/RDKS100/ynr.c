/**
 * @file ynr.c
 * @brief YNR node (2D/3D noise reduction) between ISP and PYM.
 * @brief ISP 与 PYM 之间的 YNR 节点（2D/3D 去噪）。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "RDKS100.h"

#include <string.h>

#include <ynr_cfg.h>

int ynr_open(hbn_vnode_handle_t *ynr, uint32_t width, uint32_t height,
             uint32_t hw_id, uint32_t slot_id)
{
    struct ynr_init_attr attr;
    memset(&attr, 0, sizeof(attr));
    attr.work_mode  = 1;   /* manual mode, matching the BSP YNR flow. 手动模式，与 BSP YNR 通路一致。 */
    attr.slot_id    = slot_id;
    attr.width      = width;
    attr.height     = height;
    /* BSP sensor presets set nr_static_switch = (nr3d_en << 1) | nr2d_en,
     * dma_output_en = 1 and in_stride = {width, height}; without these the
     * node passes frames through without real 2D/3D denoising.
     * BSP 传感器配置设 nr_static_switch = (nr3d_en << 1) | nr2d_en、
     * dma_output_en = 1、in_stride = {width, height}；不设这几项节点只是通帧，
     * 没有真正做 2D/3D 降噪。 */
    attr.nr_static_switch = 0b11;
    attr.in_stride[0] = width;
    attr.in_stride[1] = height;
    attr.nr2d_en    = 1;
    attr.nr3d_en    = 1;
    attr.dma_output_en = 1;
    attr.debug_en   = 0;

    if (hbn_vnode_open(HB_YNR, hw_id, AUTO_ALLOC_ID, ynr) != 0) {
        *ynr = 0;
        return -1;
    }
    if (hbn_vnode_set_attr(*ynr, &attr) != 0)
        return -1;

    /* The BSP sets channel 0 and 1 input attributes; the online output is channel 1.
     * BSP 同时设置通道 0 和 1 的输入属性；在线输出为通道 1。 */
    struct hobot_ynr_channel_input_config input_cfg;
    memset(&input_cfg, 0, sizeof(input_cfg));
    if (hbn_vnode_set_ichn_attr(*ynr, 0, &input_cfg) != 0 ||
        hbn_vnode_set_ichn_attr(*ynr, 1, &input_cfg) != 0)
        return -1;

    struct hobot_ynr_channel_output_config output_cfg;
    memset(&output_cfg, 0, sizeof(output_cfg));
    if (hbn_vnode_set_ochn_attr(*ynr, 0, &output_cfg) != 0)
        return -1;

    if (attr.nr3d_en == 1u) {
        hbn_buf_alloc_attr_t alloc;
        memset(&alloc, 0, sizeof(alloc));
        alloc.buffers_num = 3;
        alloc.is_contig = 1;
        alloc.flags = HB_MEM_USAGE_CPU_READ_OFTEN |
                      HB_MEM_USAGE_CPU_WRITE_OFTEN |
                      HB_MEM_USAGE_CACHED;
        if (hbn_vnode_set_ochn_buf_attr(*ynr, 0, &alloc) != 0)
            return -1;
    }
    return 0;
}
