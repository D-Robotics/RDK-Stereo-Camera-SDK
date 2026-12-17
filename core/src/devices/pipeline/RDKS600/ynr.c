/**
 * @file ynr.c
 * @brief YNR (2D/3D noise reduction) node between the ISP and PYM/GDC.
 * 在 ISP 与 PYM/GDC 之间插入 YNR（2D/3D 降噪）节点。
 *
 * The YNR is a separate hardware block that only receives data through the
 * ISP online stream (ch1); the ISP offline YUV420 output (ch0) never reaches it.
 * 见 ynr-fix-plan.md。YNR 是独立硬件，只能经 ISP 在线流（ch1）接入；
 * ISP 落 DDR 的 YUV420 输出（ch0）不会流向它。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "RDKS600.h"

#include <stdio.h>
#include <string.h>

int ynr_open(hbn_vnode_handle_t *ynr, uint32_t width, uint32_t height,
             uint32_t hw_id, uint32_t slot_id, int nr2d_en, int nr3d_en)
{
    struct ynr_init_attr attr;
    memset(&attr, 0, sizeof(attr));

    attr.work_mode      = 1;                 /* 1 = Manual, as the S600 platform preset */
    attr.slot_id        = slot_id;           /* must equal the ISP slot it hangs off */
    attr.width          = width;
    attr.height         = height;
    attr.in_stride[0]   = width;             /* Y stride */
    attr.in_stride[1]   = width;             /* UV stride */
    attr.nr2d_en        = nr2d_en ? 1u : 0u;
    attr.nr3d_en        = nr3d_en ? 1u : 0u;
    attr.nr_static_switch = (attr.nr3d_en << 1) | attr.nr2d_en;
    attr.dma_output_en  = attr.nr3d_en;      /* 3DNR pixel output to AXI, as the preset */
    attr.debug_en       = 0;

    if (hbn_vnode_open(HB_YNR, hw_id, AUTO_ALLOC_ID, ynr) != 0) {
        fprintf(stderr, "dsc ynr_open: hbn_vnode_open(HB_YNR) failed\n");
        *ynr = 0;
        return -1;
    }
    if (hbn_vnode_set_attr(*ynr, &attr) != 0) {
        fprintf(stderr, "dsc ynr_open: set_attr failed\n");
        return -1;
    }

    struct hobot_ynr_channel_input_config ichn;
    memset(&ichn, 0, sizeof(ichn));
    if (hbn_vnode_set_ichn_attr(*ynr, 0, &ichn) != 0 ||
        hbn_vnode_set_ichn_attr(*ynr, 1, &ichn) != 0) {
        fprintf(stderr, "dsc ynr_open: set_ichn_attr failed\n");
        return -1;
    }

    struct hobot_ynr_channel_output_config ochn;
    memset(&ochn, 0, sizeof(ochn));
    if (hbn_vnode_set_ochn_attr(*ynr, 0, &ochn) != 0) {
        fprintf(stderr, "dsc ynr_open: set_ochn_attr failed\n");
        return -1;
    }

    if (attr.nr3d_en) {
        hbn_buf_alloc_attr_t alloc_attr;
        memset(&alloc_attr, 0, sizeof(alloc_attr));
        alloc_attr.buffers_num = 3;
        alloc_attr.is_contig = 1;
        alloc_attr.flags = HB_MEM_USAGE_CPU_READ_OFTEN |
                           HB_MEM_USAGE_CPU_WRITE_OFTEN |
                           HB_MEM_USAGE_CACHED;
        if (hbn_vnode_set_ochn_buf_attr(*ynr, 0, &alloc_attr) != 0) {
            fprintf(stderr, "dsc ynr_open: set_ochn_buf_attr failed\n");
            return -1;
        }
    }

    return 0;
}
