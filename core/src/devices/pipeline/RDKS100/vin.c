/**
 * @file vin.c
 * @brief vin node: MIPI capture (CIM) plus the LPWM exposure trigger.
 *
 * The LPWM channels share one frame period and one pulse shape, so both eyes are
 * triggered in lockstep. That period is also the master time base of the SDK's IMU
 * FSYNC tracker (see src/dsc.cpp), which is why it is derived from the configured
 * frame rate rather than passed in by the caller.
 *
 * The function contract (parameters, units, ownership, return value) is documented
 * with the declaration in RDKS100.h.
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "RDKS100.h"

#include <string.h>

#define DSC_VIN_RAW10 0x2B

/* VCON buses, from the platform's S100 config for this sensor; the stack does not derive
 * them from the device tree, so they are stated here. */
#define DSC_VIN_VCON_BUS_MAIN   2
#define DSC_VIN_VCON_BUS_SECOND 2

/* Number of driver-held capture buffers for the VIN output; the platform's S100
 * configuration uses 6 for this sensor. */
#define DSC_VIN_BUF_NUM 6

/* Bytes per line of the RAW10 output, aligned to the 32-byte plane boundary the ISP also
 * uses; it refuses the bind when the two strides disagree. 1088 -> 1360 -> 1376. */
#define DSC_VIN_WSTRIDE_ALIGN 32U

int vin_open(hbn_vnode_handle_t *vin, int mipi_rx,
             uint32_t width, uint32_t height, uint32_t fps)
{
    /* LPWM frame timing.  period holds pulse_period - 1 and the offset centres the
       1 ms high pulse inside the frame window, so the software trigger that restarts the
       waveform once per second never coincides with a pulse edge and exactly fps pulses
       are emitted per second. */
    const uint32_t pulse_period_us = 1000000U / fps;
    const uint32_t high_us = 1000U;
    const uint32_t remainder_us = 1000000U - pulse_period_us * fps;
    const uint32_t phase_us = remainder_us + (pulse_period_us - high_us) / 2U;
    const uint32_t period_us = pulse_period_us - 1U;
    const uint32_t offset_us = phase_us + 1U;

    /* Packed RAW10 line, then rounded up to the plane alignment the ISP checks against. */
    const uint32_t ochn_wstride =
        (((width * 10U / 8U) + DSC_VIN_WSTRIDE_ALIGN - 1U) / DSC_VIN_WSTRIDE_ALIGN)
        * DSC_VIN_WSTRIDE_ALIGN;

    vin_attr_t attr = { 0 };

    /* Which MIPI/virtual-connection bus this sensor sits on. */
    attr.vin_node_attr.vcon_attr.bus_main   = DSC_VIN_VCON_BUS_MAIN;
    attr.vin_node_attr.vcon_attr.bus_second = DSC_VIN_VCON_BUS_SECOND;

    /* flyby = 0: VIN writes to DDR and the ISP reads from there. */
    attr.vin_node_attr.cim_attr.mipi_en       = 1;
    attr.vin_node_attr.cim_attr.cim_isp_flyby = 0;
    attr.vin_node_attr.cim_attr.cim_pym_flyby = 0;
    attr.vin_node_attr.cim_attr.mipi_rx       = (uint32_t)mipi_rx;
    attr.vin_node_attr.cim_attr.vc_index      = 0;   /* virtual channel, matching camera.c */
    attr.vin_node_attr.cim_attr.ipi_channels  = 1;
    attr.vin_node_attr.cim_attr.y_uv_swap     = 0;   /* RAW10: no luma/chroma swap */

    attr.vin_node_attr.cim_attr.func.enable_frame_id   = 1;
    attr.vin_node_attr.cim_attr.func.set_init_frame_id = 1;
    attr.vin_node_attr.cim_attr.func.enable_pattern    = 0;   /* test pattern off */
    attr.vin_node_attr.cim_attr.func.lpwm_trig_sel     = (int32_t)LPWM_CHN_INVALID;

    attr.vin_node_attr.cim_attr.rdma_input.rdma_en = 0;

    attr.vin_node_attr.magicNumber = DSC_S100_MAGIC_NUMBER;

    /* LPWM exposure trigger: all four channels use the same period and the same raw
       driver offset/duty values, so their outputs share one time base. */
    for (uint32_t ch = 0; ch < 4; ch++) {
        attr.vin_node_attr.lpwm_attr.lpwm_chn_attr[ch].enable        = 1;
        attr.vin_node_attr.lpwm_attr.lpwm_chn_attr[ch].trigger_source = 0;
        attr.vin_node_attr.lpwm_attr.lpwm_chn_attr[ch].trigger_mode   = 0;
        attr.vin_node_attr.lpwm_attr.lpwm_chn_attr[ch].period         = period_us;
        attr.vin_node_attr.lpwm_attr.lpwm_chn_attr[ch].offset         = offset_us;
        attr.vin_node_attr.lpwm_attr.lpwm_chn_attr[ch].duty_time      = 999;
        attr.vin_node_attr.lpwm_attr.lpwm_chn_attr[ch].threshold      = 0;
        attr.vin_node_attr.lpwm_attr.lpwm_chn_attr[ch].adjust_step    = 0;
    }

    /* Input channel: the frame the sensor produces. */
    attr.vin_ichn_attr.width  = width;
    attr.vin_ichn_attr.height = height;
    attr.vin_ichn_attr.format = DSC_VIN_RAW10;

    /* To DDR, RAW10 with a 2-byte-per-pixel stride. */
    attr.vin_ochn_attr[VIN_MAIN_FRAME].ddr_en = 1;
    attr.vin_ochn_attr[VIN_MAIN_FRAME].vin_basic_attr.format    = DSC_VIN_RAW10;
    attr.vin_ochn_attr[VIN_MAIN_FRAME].vin_basic_attr.wstride   = ochn_wstride;
    attr.vin_ochn_attr[VIN_MAIN_FRAME].vin_basic_attr.pack_mode = 1;
    attr.vin_ochn_attr[VIN_MAIN_FRAME].pingpong_ring = 1;
    attr.vin_ochn_attr[VIN_MAIN_FRAME].magicNumber   = DSC_S100_MAGIC_NUMBER;

    attr.vin_ochn_buff_attr[VIN_MAIN_FRAME].buffers_num = DSC_VIN_BUF_NUM;

    attr.magicNumber = DSC_S100_MAGIC_NUMBER;

    /* The node's hw_id is the MIPI receiver index, as in the platform's camera stack. */
    if (hbn_vnode_open(HB_VIN, (uint32_t)mipi_rx, AUTO_ALLOC_ID, vin) != 0) {
        *vin = 0;
        return -1;
    }
    if (hbn_vnode_set_attr(*vin, &attr) != 0 ||
        hbn_vnode_set_ichn_attr(*vin, 0, &attr.vin_ichn_attr) != 0 ||
        hbn_vnode_set_ochn_attr(*vin, 0, &attr.vin_ochn_attr[VIN_MAIN_FRAME]) != 0)
        return -1;

    hbn_buf_alloc_attr_t alloc = {
        .buffers_num = DSC_VIN_BUF_NUM,
        .is_contig = 1,
        .flags = HB_MEM_USAGE_CPU_READ_OFTEN |
                 HB_MEM_USAGE_CPU_WRITE_OFTEN |
                 HB_MEM_USAGE_CACHED,
    };
    if (hbn_vnode_set_ochn_buf_attr(*vin, 0, &alloc) != 0)
        return -1;
    return 0;
}
