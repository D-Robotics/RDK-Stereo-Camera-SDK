/**
 * @file flow.c
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "RDKS100.h"

int vflow_build_main(hbn_vflow_handle_t *vflow, camera_handle_t cam_fd,
                     hbn_vnode_handle_t vin, hbn_vnode_handle_t isp,
                     hbn_vnode_handle_t ynr, hbn_vnode_handle_t pym1)
{
    if (hbn_vflow_create(vflow) != 0) {
        *vflow = 0;
        return -1;
    }
    if (hbn_vflow_add_vnode(*vflow, vin) != 0 ||
        hbn_vflow_add_vnode(*vflow, isp) != 0 ||
        hbn_vflow_add_vnode(*vflow, ynr) != 0 ||
        hbn_vflow_add_vnode(*vflow, pym1) != 0)
        return -1;

    /* VIN writes DDR and feeds the offline ISP.  VIN 写 DDR，供离线 ISP 使用。 */
    if (hbn_vflow_bind_vnode(*vflow, vin, 0, isp, 0) != 0)
        return -1;
    /* ISP -> YNR -> PYM are wired online.  ISP -> YNR -> PYM 经在线通道串接。 */
    if (hbn_vflow_bind_vnode(*vflow, isp, 1, ynr, 0) != 0)
        return -1;
    if (hbn_vflow_bind_vnode(*vflow, ynr, 1, pym1, 0) != 0)
        return -1;

    if (hbn_camera_attach_to_vin(cam_fd, vin) != 0)
        return -1;
    return 0;
}

int vflow_build_post(hbn_vflow_handle_t *vflow,
                     hbn_vnode_handle_t pym, hbn_vnode_handle_t gdc)
{
    if (hbn_vflow_create(vflow) != 0) {
        *vflow = 0;
        return -1;
    }
    if (hbn_vflow_add_vnode(*vflow, pym) != 0)
        return -1;
    if (gdc != 0) {
        if (hbn_vflow_add_vnode(*vflow, gdc) != 0)
            return -1;
        /* PYM output channel 0 pulls the frame into GDC.  PYM 输出通道 0 把帧拉入 GDC。 */
        if (hbn_vflow_bind_vnode(*vflow, pym, 0, gdc, 0) != 0)
            return -1;
    }
    return 0;
}

void teardown_flow(hbn_vflow_handle_t vflow)
{
    if (vflow != 0) {
        hbn_vflow_stop(vflow);
        hbn_vflow_destroy(vflow);
    }
}

void teardown_cam(hbn_vflow_handle_t vflow, camera_handle_t cam_fd)
{
    teardown_flow(vflow);
    if (cam_fd != 0)
        hbn_camera_destroy(cam_fd);
}
