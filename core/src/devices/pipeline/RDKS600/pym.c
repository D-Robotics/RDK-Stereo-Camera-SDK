/**
 * @file pym.c
 * Buffer counts, handshaking and blanking follow the SC132GS BSP preset.
 * 缓冲数量、握手和消隐参数沿用 SC132GS 的 BSP 配置。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "RDKS600.h"

#include <string.h>

/* PYM requires 16-byte strides, as in the BSP.
 * PYM 的行跨度按 BSP 要求对齐到 16 字节。 */
#define DSC_ALIGN_16(v) (((v) + 15u) & ~15u)

#define DSC_PYM_BL_MAX_EN      5
#define DSC_PYM_SUFFIX_HB      100
#define DSC_PYM_PREFIX_HB      2
#define DSC_PYM_SUFFIX_VB      10
#define DSC_PYM_PREFIX_VB      0
#define DSC_PYM_OUTPUT_BUF_NUM 6
#define DSC_PYM_FB_BUF_NUM     2
#define DSC_PYM_BUF_NUM        3

static int pym_set_group(pym_cfg_t *cfg, uint32_t in_w, uint32_t in_h,
                         uint32_t index, const pym_plan_t *plan)
{
    if (!plan || plan->out_w == 0 || plan->out_h == 0)
        return 0;
    if (plan->region_w == 0 || plan->region_h == 0 ||
        plan->sel > 1 || plan->layer > 3)
        return -1;

    /* The PYM scales a layer window to the output; the region/output ratio
     * must stay within [1, 2) per axis.
     * PYM 把层内窗口缩放到输出；区域与输出的比例每轴须在 [1, 2) 内。 */
    if (plan->region_w < plan->out_w || plan->region_h < plan->out_h ||
        plan->region_w >= 2 * plan->out_w || plan->region_h >= 2 * plan->out_h)
        return -1;

    uint32_t layer_w = in_w, layer_h = in_h;
    if (plan->sel == 1) {
        layer_w = (in_w >> (plan->layer + 1)) & ~1u;
        layer_h = (in_h >> (plan->layer + 1)) & ~1u;
    }
    if (plan->start_x + plan->region_w > layer_w ||
        plan->start_y + plan->region_h > layer_h)
        return -1;

    cfg->chn_ctrl.ds_roi_sel[index]   = (uint8_t)plan->sel;
    cfg->chn_ctrl.ds_roi_layer[index] = (uint8_t)plan->layer;

    roi_box_t *box = &cfg->chn_ctrl.ds_roi_info[index];
    box->start_left     = plan->start_x;
    box->start_top      = plan->start_y;
    box->region_width   = plan->region_w;
    box->region_height  = plan->region_h;
    box->out_width      = plan->out_w;
    box->out_height     = plan->out_h;
    box->wstride_y      = DSC_ALIGN_16(plan->out_w);
    box->wstride_uv     = DSC_ALIGN_16(plan->out_w);
    box->vstride        = plan->out_h;
    cfg->chn_ctrl.ds_roi_en |= (uint8_t)(1u << index);
    return 0;
}

int pym_open(hbn_vnode_handle_t *pym,
             uint32_t in_w, uint32_t in_h,
             const pym_plan_t *group0, const pym_plan_t *group1,
             uint32_t hw_id, uint32_t slot_id, int m2m)
{
    pym_cfg_t cfg = { 0 };

    cfg.hw_id    = hw_id;
    cfg.slot_id  = slot_id;
    cfg.pym_mode = m2m ? PYM_M2M_MODE : PYM_MANUAL_MODE;

    cfg.pingpong_ring        = 0;
    cfg.output_buf_num       = DSC_PYM_OUTPUT_BUF_NUM;
    cfg.fb_buf_num           = DSC_PYM_FB_BUF_NUM;
    cfg.timeout              = 0;
    cfg.threshold_time       = 0;
    cfg.layer_num_trans_next = 0;
    cfg.layer_num_share_prev = -1;
    cfg.out_buf_noinvalid    = 1;
    cfg.out_buf_noncached    = 0;
    cfg.in_buf_noclean       = 1;
    cfg.in_buf_noncached     = 0;

    cfg.chn_ctrl.pixel_num_before_sol = 2;
    cfg.chn_ctrl.invalid_head_lines   = 0;
    cfg.chn_ctrl.src_in_width         = in_w;
    cfg.chn_ctrl.src_in_height        = in_h;
    cfg.chn_ctrl.src_in_stride_y      = DSC_ALIGN_16(in_w);
    cfg.chn_ctrl.src_in_stride_uv     = DSC_ALIGN_16(in_w);
    cfg.chn_ctrl.suffix_hb_val        = DSC_PYM_SUFFIX_HB;
    cfg.chn_ctrl.prefix_hb_val        = DSC_PYM_PREFIX_HB;
    cfg.chn_ctrl.suffix_vb_val        = DSC_PYM_SUFFIX_VB;
    cfg.chn_ctrl.prefix_vb_val        = DSC_PYM_PREFIX_VB;
    cfg.chn_ctrl.bl_max_layer_en      = DSC_PYM_BL_MAX_EN;
    cfg.chn_ctrl.ds_roi_uv_bypass     = 0;
    cfg.chn_ctrl.ds_roi_en            = 0;

    if (pym_set_group(&cfg, in_w, in_h, 0, group0) != 0 ||
        pym_set_group(&cfg, in_w, in_h, 1, group1) != 0)
        return -1;
    if (cfg.chn_ctrl.ds_roi_en == 0)
        return -1;

    /* The driver validates only enabled slots, but copies the whole config.
     * Preset the unused slots to reduced layers.
     * 驱动只校验已启用的槽位，但会复制整份配置。未用槽位预设为降采样层。 */
    for (uint32_t i = 1; i < MAX_DS_NUM; i++) {
        if (cfg.chn_ctrl.ds_roi_en & (1u << i))
            continue;
        cfg.chn_ctrl.ds_roi_sel[i]   = 1;
        cfg.chn_ctrl.ds_roi_layer[i] = (uint8_t)(i - 1);
    }

    cfg.magicNumber = DSC_S600_MAGIC_NUMBER;

    if (hbn_vnode_open(HB_PYM, cfg.hw_id, AUTO_ALLOC_ID, pym) != 0) {
        *pym = 0;
        return -1;
    }
    if (hbn_vnode_set_attr(*pym, &cfg) != 0 ||
        hbn_vnode_set_ichn_attr(*pym, 0, &cfg) != 0 ||
        hbn_vnode_set_ochn_attr(*pym, 0, &cfg) != 0)
        return -1;

    hbn_buf_alloc_attr_t alloc = {
        .buffers_num = DSC_PYM_BUF_NUM,
        .is_contig = 1,
        .flags = HB_MEM_USAGE_CPU_READ_OFTEN |
                 HB_MEM_USAGE_CPU_WRITE_OFTEN |
                 HB_MEM_USAGE_CACHED |
                 HB_MEM_USAGE_GRAPHIC_CONTIGUOUS_BUF,
    };
    if (hbn_vnode_set_ochn_buf_attr(*pym, 0, &alloc) != 0)
        return -1;
    return 0;
}
