/**
 * @file flow.c
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "RDKS600.h"

#include <stdio.h>
#include <string.h>

int vflow_build(hbn_vflow_handle_t *vflow, camera_handle_t cam_fd,
                hbn_vnode_handle_t vin, hbn_vnode_handle_t isp,
                hbn_vnode_handle_t gdc, hbn_vnode_handle_t pym,
                hbn_vnode_handle_t ynr,
                uint32_t pym_chn, int gdc_before_pym,
                hbn_vnode_handle_t *out_node, uint32_t *out_chn)
{
    if (hbn_vflow_create(vflow) != 0) {
        *vflow = 0;
        return -1;
    }
    if (hbn_vflow_add_vnode(*vflow, vin) != 0 ||
        (isp != 0 && hbn_vflow_add_vnode(*vflow, isp) != 0) ||
        (gdc != 0 && hbn_vflow_add_vnode(*vflow, gdc) != 0) ||
        (pym != 0 && hbn_vflow_add_vnode(*vflow, pym) != 0) ||
        (ynr != 0 && hbn_vflow_add_vnode(*vflow, ynr) != 0))
        return -1;

    /*
     * The caller chooses the order after vin -> isp:
     *
     *   gdc_before_pym == 0: isp -> pym -> [gdc]. PYM scales; a GDC, when present, only
     *     transforms the frame it is handed.
     *   gdc_before_pym == 1: isp -> gdc -> [pym]. The GDC rectifies; when a PYM is present
     *     it windows and scales the rectified frame, otherwise the GDC is the terminal node
     *     and its rectified (already output-sized) frame is read directly.
     *
     * YNR is an online-only node: it consumes the ISP ch1 online stream and feeds PYM
     * online, so it must be followed by a PYM (which buffers to DDR for the terminal
     * GDC / read point). GDC is always offline and reads from PYM's DDR.
     * YNR 只走在线：从 ISP ch1 在线流取数、在线喂给 PYM，故 YNR 之后必须接 PYM。
     */
    if(isp != 0 && hbn_vflow_bind_vnode(*vflow, vin, 0, isp, 0) != 0)return -1;

    if (ynr != 0) {
        if(hbn_vflow_bind_vnode(*vflow, isp, 1, ynr, 0) != 0){
            fprintf(stderr, "dsc vflow: bind isp ch1 -> ynr failed\n");
            return -1;
        }
        if(hbn_vflow_bind_vnode(*vflow, ynr, 1, pym, 0) != 0){
            fprintf(stderr, "dsc vflow: bind ynr ch1 -> pym failed\n");
            return -1;
        }
        if(gdc != 0){
            if(hbn_vflow_bind_vnode(*vflow, pym, pym_chn, gdc, 0) != 0)return -1;
            *out_node = gdc;
            *out_chn  = 0;
        }
        else{
            *out_node = pym;
            *out_chn  = pym_chn;
        }
    }
    else if(gdc_before_pym && gdc != 0 && isp != 0){
        if(hbn_vflow_bind_vnode(*vflow, isp, 0, gdc, 0) != 0) return -1;
        if(pym != 0){
            if(hbn_vflow_bind_vnode(*vflow, gdc, 0, pym, 0) != 0) return -1;
            *out_node = pym;
            *out_chn  = pym_chn;
        }
        else{
            /* Terminal GDC: read the rectified frame straight from the GDC. */
            *out_node = gdc;
            *out_chn  = 0;
        }
    }
    else if(pym != 0 && isp != 0){
        if(hbn_vflow_bind_vnode(*vflow, isp, 0, pym, 0) != 0) return -1;
        if(gdc != 0){
            if(hbn_vflow_bind_vnode(*vflow, pym, pym_chn, gdc, 0) != 0) return -1;
            *out_node = gdc;
            *out_chn  = 0;
        }
        else{
            *out_node = pym;
            *out_chn  = pym_chn;
        }
    }
    else if(gdc != 0){
        *out_node = gdc;
        *out_chn  = 0;
    }
    else if(isp != 0){
        *out_node = isp;
        *out_chn  = 0;
    }
    else{
        *out_node = vin;
        *out_chn  = 0;
    }

    if(hbn_camera_attach_to_vin(cam_fd, vin) != 0)return -1;

    return 0;
}

void teardown_cam(hbn_vflow_handle_t vflow, camera_handle_t cam_fd,
                  hbn_vnode_handle_t vin, hbn_vnode_handle_t isp,
                  hbn_vnode_handle_t pym, hbn_vnode_handle_t gdc,
                  hb_mem_common_buf_t *gdc_bin, int reset_gpio)
{
    (void)vin; (void)isp; (void)pym; (void)gdc; (void)reset_gpio;

    if(vflow != 0){
        hbn_vflow_stop(vflow);
        hbn_vflow_destroy(vflow);
    }

    if(cam_fd != 0)hbn_camera_destroy(cam_fd);

    if(gdc_bin != 0 && gdc_bin->fd != 0){
        hb_mem_free_buf(gdc_bin->fd);
        memset(gdc_bin, 0, sizeof(*gdc_bin));
    }
}
