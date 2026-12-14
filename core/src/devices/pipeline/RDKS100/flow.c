/**
 * @file flow.c
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "RDKS100.h"

#include <string.h>

/* One eye. Native is read from the ISP DDR output. With a GDC, the rectify
 * chain is VIN -> ISP (online) -> YNR (online) -> PYM -> GDC.
 * 单目链路。原生流从 ISP 的 DDR 输出取帧。有 GDC 时，矫正链路为
 * VIN -> ISP（在线）-> YNR（在线）-> PYM -> GDC。 */
int vflow_build(hbn_vflow_handle_t *vflow, camera_handle_t cam_fd,
                hbn_vnode_handle_t vin, hbn_vnode_handle_t isp,
                hbn_vnode_handle_t ynr, hbn_vnode_handle_t pym,
                hbn_vnode_handle_t gdc)
{
    if (hbn_vflow_create(vflow) != 0) {
        *vflow = 0;
        return -1;
    }
    if (hbn_vflow_add_vnode(*vflow, vin) != 0 ||
        (isp != 0 && hbn_vflow_add_vnode(*vflow, isp) != 0))
        return -1;
    if (gdc != 0 &&
        (hbn_vflow_add_vnode(*vflow, ynr) != 0 ||
         hbn_vflow_add_vnode(*vflow, pym) != 0 ||
         hbn_vflow_add_vnode(*vflow, gdc) != 0))
        return -1;

    /* VIN writes DDR and feeds the offline ISP.  VIN 写 DDR，供离线 ISP 使用。 */
    if (isp != 0 && hbn_vflow_bind_vnode(*vflow, vin, 0, isp, 0) != 0)
        return -1;

    if (gdc != 0) {
        /* ISP and YNR are wired online to the next node.  ISP、YNR 经在线通道接下一节点。 */
        if (hbn_vflow_bind_vnode(*vflow, isp, 1, ynr, 0) != 0 ||
            hbn_vflow_bind_vnode(*vflow, ynr, 1, pym, 0) != 0 ||
            hbn_vflow_bind_vnode(*vflow, pym, 0, gdc, 0) != 0)
            return -1;
    }

    if (hbn_camera_attach_to_vin(cam_fd, vin) != 0)
        return -1;

    return 0;
}

void teardown_cam(hbn_vflow_handle_t vflow, camera_handle_t cam_fd)
{
    if (vflow != 0) {
        hbn_vflow_stop(vflow);
        hbn_vflow_destroy(vflow);
    }

    if (cam_fd != 0)
        hbn_camera_destroy(cam_fd);
}
