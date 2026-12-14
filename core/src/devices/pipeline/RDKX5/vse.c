/**
 * @file vse.c
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "RDKX5.h"

#include <string.h>

#define VSE_CHANNELS 6

int vse_open(hbn_vnode_handle_t *vse, uint32_t in_w, uint32_t in_h,
             uint32_t ch0_en, uint32_t ch0_w, uint32_t ch0_h,
             uint32_t ch1_en, uint32_t ch1_w, uint32_t ch1_h,
             uint32_t ch2_en, uint32_t ch2_w, uint32_t ch2_h,
             uint32_t ch3_en, uint32_t ch3_w, uint32_t ch3_h,
             uint32_t ch4_en, uint32_t ch4_w, uint32_t ch4_h,
             uint32_t ch5_en, uint32_t ch5_w, uint32_t ch5_h)
{
    const uint32_t en[VSE_CHANNELS] = {ch0_en, ch1_en, ch2_en, ch3_en, ch4_en, ch5_en};
    const uint32_t width[VSE_CHANNELS] = {ch0_w, ch1_w, ch2_w, ch3_w, ch4_w, ch5_w};
    const uint32_t height[VSE_CHANNELS] = {ch0_h, ch1_h, ch2_h, ch3_h, ch4_h, ch5_h};

    vse_attr_t attr = { 0 };
    vse_ichn_attr_t ichn = {
        .width = in_w, .height = in_h,
        .fmt = FRM_FMT_NV12, .bit_width = 8,
    };

    if (hbn_vnode_open(HB_VSE, 0, AUTO_ALLOC_ID, vse) != 0) {
        *vse = 0;
        return -1;
    }
    if (hbn_vnode_set_attr(*vse, &attr) != 0 ||
        hbn_vnode_set_ichn_attr(*vse, 0, &ichn) != 0)
        return -1;

    hbn_buf_alloc_attr_t alloc = {
        .buffers_num = 5,
        .is_contig = 1,
        .flags = HB_MEM_USAGE_CPU_READ_OFTEN |
                 HB_MEM_USAGE_CPU_WRITE_OFTEN |
                 HB_MEM_USAGE_CACHED |
                 HB_MEM_USAGE_GRAPHIC_CONTIGUOUS_BUF,
    };

    for (uint32_t chn = 0; chn < VSE_CHANNELS; ++chn) {
        if (!en[chn])
            continue;

        if (!width[chn] || !height[chn])
            return -1;

        /* Reject channel sizes that do not keep the input aspect ratio exactly.
           拒绝宽高比与输入不一致的通道尺寸。 */
        const uint64_t scaled = (uint64_t)in_w * height[chn];
        const uint64_t reference = (uint64_t)width[chn] * in_h;
        const uint64_t tolerance = 0;
        if (scaled > reference + tolerance || reference > scaled + tolerance)
            return -1;

        vse_ochn_attr_t ochn = {
            .chn_en = CAM_TRUE,
            .roi = { .x = 0, .y = 0, .w = in_w, .h = in_h },
            .target_w = width[chn], .target_h = height[chn],
            .fmt = FRM_FMT_NV12, .bit_width = 8,
        };
        hbn_buf_alloc_attr_t channel_alloc = alloc;
        if (hbn_vnode_set_ochn_attr(*vse, chn, &ochn) != 0 ||
            hbn_vnode_set_ochn_buf_attr(*vse, chn, &channel_alloc) != 0)
            return -1;
    }
    return 0;
}
