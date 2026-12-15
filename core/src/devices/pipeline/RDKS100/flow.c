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

/* One eye: VIN -> ISP (online) -> YNR (online) -> PYM, with PYM output channel
 * 0 bound to GDC when present. The native stream is read from the PYM output
 * group, so it needs no separate binding.
 * 单目链路：VIN -> ISP（在线）-> YNR（在线）-> PYM；有 GDC 时 PYM 输出通道 0
 * 绑定到 GDC。原生流从 PYM 输出组取帧，无需单独绑定。 */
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
        (isp != 0 && hbn_vflow_add_vnode(*vflow, isp) != 0) ||
        (ynr != 0 && hbn_vflow_add_vnode(*vflow, ynr) != 0) ||
        (pym != 0 && hbn_vflow_add_vnode(*vflow, pym) != 0) ||
        (gdc != 0 && hbn_vflow_add_vnode(*vflow, gdc) != 0))
        return -1;

    /* VIN writes DDR and feeds the offline ISP.  VIN 写 DDR，供离线 ISP 使用。 */
    if (isp != 0 && hbn_vflow_bind_vnode(*vflow, vin, 0, isp, 0) != 0)
        return -1;
    /* ISP and YNR are wired online to the next node.  ISP、YNR 经在线通道接下一节点。 */
    if (isp != 0 && ynr != 0 && hbn_vflow_bind_vnode(*vflow, isp, 1, ynr, 0) != 0)
        return -1;
    if (ynr != 0 && pym != 0 && hbn_vflow_bind_vnode(*vflow, ynr, 1, pym, 0) != 0)
        return -1;
    /* GDC gets PYM channel 0; YNR -> PYM binds pull frames, so this path does not. */
    if (gdc != 0 && (pym == 0 || hbn_vflow_bind_vnode(*vflow, pym, 0, gdc, 0) != 0))
        return -1;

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
