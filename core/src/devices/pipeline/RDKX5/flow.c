/**
 * @file flow.c
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "RDKX5.h"

#include <string.h>

int vflow_build(
    hbn_vflow_handle_t *vflow,
    camera_handle_t cam_fd,
    hbn_vnode_handle_t vin, uint32_t vin_chn,
    hbn_vnode_handle_t isp, uint32_t isp_chn,
    hbn_vnode_handle_t vse,
    uint32_t native_vse_chn, hbn_vnode_handle_t native_gdc, uint32_t native_gdc_chn,
    hbn_vnode_handle_t *native_out_node, uint32_t *native_out_chn,
    uint32_t rectify_vse_chn, hbn_vnode_handle_t rectify_gdc, uint32_t rectify_gdc_chn,
    hbn_vnode_handle_t *rectify_out_node, uint32_t *rectify_out_chn)
{
    if(hbn_vflow_create(vflow) != 0){ *vflow = 0; return -1; }

    if(hbn_vflow_add_vnode(*vflow, vin) != 0) return -1;
    if(hbn_vflow_add_vnode(*vflow, isp) != 0) return -1;
    if(hbn_vflow_add_vnode(*vflow, vse) != 0) return -1;
    if(native_gdc && hbn_vflow_add_vnode(*vflow, native_gdc) != 0) return -1;
    if(rectify_gdc && hbn_vflow_add_vnode(*vflow, rectify_gdc) != 0) return -1;

    if(hbn_vflow_bind_vnode(*vflow, vin, vin_chn, isp, 0) != 0) return -1;
    if(hbn_vflow_bind_vnode(*vflow, isp, isp_chn, vse, 0) != 0) return -1;
    if(native_gdc &&
       hbn_vflow_bind_vnode(*vflow, vse, native_vse_chn, native_gdc, 0) != 0) return -1;
    if(rectify_gdc &&
       hbn_vflow_bind_vnode(*vflow, vse, rectify_vse_chn, rectify_gdc, 0) != 0) return -1;
    if(hbn_camera_attach_to_vin(cam_fd, vin) != 0) return -1;

    if (native_out_node) {
        *native_out_node = native_gdc ? native_gdc : vse;
        *native_out_chn = native_gdc ? native_gdc_chn : native_vse_chn;
    }
    if (rectify_out_node) {
        *rectify_out_node = rectify_gdc ? rectify_gdc : vse;
        *rectify_out_chn = rectify_gdc ? rectify_gdc_chn : rectify_vse_chn;
    }
    return 0;
}

void teardown_cam(hbn_vflow_handle_t vflow, camera_handle_t cam_fd)
{
    if(vflow != 0){
        hbn_vflow_stop(vflow);
        hbn_vflow_destroy(vflow);
    }

    if(cam_fd != 0)hbn_camera_destroy(cam_fd);
}
