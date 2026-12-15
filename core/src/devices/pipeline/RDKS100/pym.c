/**
 * @file pym.c
 * Buffer counts, handshaking and blanking follow the SC132GS BSP preset:
 * hobot_mipi_cam: src/s100/sensor/sc132gs_linear_1088x1280_raw10_30fps_1lane.c.
 * 缓冲数量、握手和消隐参数沿用上述 SC132GS BSP 配置。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "RDKS100.h"

#include <string.h>

/* PYM requires 16-byte strides, as in the BSP.
 * PYM 的行跨度按 BSP 要求对齐到 16 字节。 */
#define DSC_ALIGN_16(v) (((v) + 15u) & ~15u)

#define DSC_PYM_BL_MAX_EN      5
#define DSC_PYM_SUFFIX_HB      68
#define DSC_PYM_PREFIX_HB      2
#define DSC_PYM_SUFFIX_VB      20
#define DSC_PYM_PREFIX_VB      2
#define DSC_PYM_OUTPUT_BUF_NUM 6
#define DSC_PYM_FB_BUF_NUM     2
#define DSC_PYM_BUF_NUM        3
#define DSC_PYM_MIN_HEIGHT     134u

/* PYM scales uniformly per axis within (1/2, 1] from one pyramid layer, so the
 * output size must fit one layer window on both axes. This mirrors
 * hobot_mipi_cam's check_pym_config().
 * PYM 在单个金字塔层上每轴可在 (1/2, 1] 内缩放，因此输出尺寸必须同时落在
 * 同一层的窗口内；与 hobot_mipi_cam 的 check_pym_config() 一致。 */
int pym_frame_plan(uint32_t in_w, uint32_t in_h,
                   uint32_t out_w, uint32_t out_h,
                   uint32_t *sel, uint32_t *layer,
                   uint32_t *region_w, uint32_t *region_h)
{
    if (!in_w || !in_h || !out_w || !out_h)
        return -1;

    const uint32_t bl2_w  = (in_w >> 1) & ~1u, bl2_h  = (in_h >> 1) & ~1u;
    const uint32_t bl4_w  = (in_w >> 2) & ~1u, bl4_h  = (in_h >> 2) & ~1u;
    const uint32_t bl8_w  = (in_w >> 3) & ~1u, bl8_h  = (in_h >> 3) & ~1u;
    const uint32_t bl16_w = (in_w >> 4) & ~1u, bl16_h = (in_h >> 4) & ~1u;

    if (out_w > in_w || out_h > in_h ||
        out_w < bl16_w || out_h < bl16_h || out_h < DSC_PYM_MIN_HEIGHT)
        return -1;

    if (out_w <= in_w && out_h <= in_h &&
        out_w > bl2_w && out_h > bl2_h) {
        *sel = 0; *layer = 0; *region_w = in_w; *region_h = in_h;
    } else if (out_w <= bl2_w && out_h <= bl2_h &&
               out_w > bl4_w && out_h > bl4_h) {
        *sel = 1; *layer = 0; *region_w = bl2_w; *region_h = bl2_h;
    } else if (out_w <= bl4_w && out_h <= bl4_h &&
               out_w > bl8_w && out_h > bl8_h) {
        *sel = 1; *layer = 1; *region_w = bl4_w; *region_h = bl4_h;
    } else if (out_w <= bl8_w && out_h <= bl8_h &&
               out_w > bl16_w && out_h > bl16_h) {
        *sel = 1; *layer = 2; *region_w = bl8_w; *region_h = bl8_h;
    } else if (out_w <= bl16_w && out_h <= bl16_h &&
               out_h >= DSC_PYM_MIN_HEIGHT) {
        *sel = 1; *layer = 3; *region_w = bl16_w; *region_h = bl16_h;
    } else if (out_w == bl2_w && out_h > bl2_h && out_h < in_h) {
        *sel = 0; *layer = 0; *region_w = in_w - 2; *region_h = in_h;
    } else if (out_h == bl2_h && out_w > bl2_w && out_w < in_w) {
        *sel = 0; *layer = 0; *region_w = in_w; *region_h = in_h - 2;
    } else if (out_w == bl4_w && out_h > bl4_h && out_h < bl2_h) {
        *sel = 1; *layer = 0; *region_w = bl2_w - 2; *region_h = bl2_h;
    } else if (out_h == bl4_h && out_w > bl4_w && out_w < bl2_w) {
        *sel = 1; *layer = 0; *region_w = bl2_w; *region_h = bl2_h - 2;
    } else if (out_w == bl8_w && out_h > bl8_h && out_h < bl4_h) {
        *sel = 1; *layer = 1; *region_w = bl4_w - 2; *region_h = bl4_h;
    } else if (out_h == bl8_h && out_w > bl8_w && out_w < bl4_w) {
        *sel = 1; *layer = 1; *region_w = bl4_w; *region_h = bl4_h - 2;
    } else {
        return -1;
    }
    return 0;
}

int pym_open(hbn_vnode_handle_t *pym, uint32_t in_w, uint32_t in_h,
             uint32_t chn0_w, uint32_t chn0_h,
             uint32_t chn1_w, uint32_t chn1_h,
             uint32_t hw_id, uint32_t slot_id)
{
    pym_cfg_t cfg = { 0 };

    /* Online input from YNR: manual mode, same slot as ISP/YNR.
     * 输入来自 YNR 在线通路：手动模式，与 ISP/YNR 使用同一 slot。 */
    cfg.hw_id    = hw_id;
    cfg.slot_id  = slot_id;
    cfg.pym_mode = PYM_MANUAL_MODE;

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

    cfg.chn_ctrl.pixel_num_before_sol = 16;
    cfg.chn_ctrl.invalid_head_lines  = 0;
    cfg.chn_ctrl.src_in_width        = in_w;
    cfg.chn_ctrl.src_in_height       = in_h;
    cfg.chn_ctrl.src_in_stride_y     = DSC_ALIGN_16(in_w);
    cfg.chn_ctrl.src_in_stride_uv    = DSC_ALIGN_16(in_w);
    cfg.chn_ctrl.suffix_hb_val       = DSC_PYM_SUFFIX_HB;
    cfg.chn_ctrl.prefix_hb_val       = DSC_PYM_PREFIX_HB;
    cfg.chn_ctrl.suffix_vb_val       = DSC_PYM_SUFFIX_VB;
    cfg.chn_ctrl.prefix_vb_val       = DSC_PYM_PREFIX_VB;
    cfg.chn_ctrl.bl_max_layer_en     = DSC_PYM_BL_MAX_EN;
    cfg.chn_ctrl.ds_roi_uv_bypass    = 0;

    const uint32_t out_w[2] = { chn0_w, chn1_w };
    const uint32_t out_h[2] = { chn0_h, chn1_h };
    cfg.chn_ctrl.ds_roi_en = 0;
    for (uint32_t i = 0; i < 2; i++) {
        if (out_w[i] == 0 || out_h[i] == 0)
            continue;
        uint32_t sel = 0, layer = 0, region_w = 0, region_h = 0;
        if (pym_frame_plan(in_w, in_h, out_w[i], out_h[i],
                           &sel, &layer, &region_w, &region_h) != 0)
            return -1;
        cfg.chn_ctrl.ds_roi_sel[i]   = (uint8_t)sel;
        cfg.chn_ctrl.ds_roi_layer[i] = (uint8_t)layer;

        roi_box_t *box = &cfg.chn_ctrl.ds_roi_info[i];
        box->start_left    = 0;
        box->start_top     = 0;
        box->region_width  = region_w;
        box->region_height = region_h;
        box->out_width     = out_w[i];
        box->out_height    = out_h[i];
        box->wstride_y     = DSC_ALIGN_16(out_w[i]);
        box->wstride_uv    = DSC_ALIGN_16(out_w[i]);
        box->vstride       = out_h[i];
        cfg.chn_ctrl.ds_roi_en |= (uint8_t)(1u << i);
    }

    /* The driver validates only enabled slots, but copies the whole config.
     * Preset the unused slots to reduced layers.
     * 驱动只校验已启用的槽位，但会复制整份配置。未用槽位预设为降采样层。 */
    for (uint32_t i = 1; i < MAX_DS_NUM; i++) {
        if (cfg.chn_ctrl.ds_roi_en & (1u << i))
            continue;
        cfg.chn_ctrl.ds_roi_sel[i]   = 1;
        cfg.chn_ctrl.ds_roi_layer[i] = (uint8_t)(i - 1);
    }

    cfg.magicNumber = DSC_S100_MAGIC_NUMBER;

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
