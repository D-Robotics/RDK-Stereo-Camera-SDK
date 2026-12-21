/**
 * @file dsc-eeprom-info.c
 * @brief Probe the EEPROM and print its model and details
 * @brief 探测 EEPROM 并打印其型号与详细信息
 *
 * usage: dsc-eeprom-info <device> <native_en> <native_width> <native_height>
 *                     <rectify_en> <rectify_width> <rectify_height> <fps> <odr>
 *
 *   Positional arguments, all required, no flags:
 *
 *   <device>         device model: GS130W | GS130WI | A1 | A1P | YG_U211A
 *   <native_en>      enable the native stream: 0 | 1
 *   <native_width>   native output width in pixels, ignored when disabled
 *   <native_height>  native output height in pixels, ignored when disabled
 *   <rectify_en>     enable the rectify stream: 0 | 1
 *   <rectify_width>  rectify output width in pixels, ignored when disabled
 *   <rectify_height> rectify output height in pixels, ignored when disabled
 *   <fps>            camera frame rate
 *   <odr>            IMU output data rate in Hz
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "dstereo_cam.h"
#include "dstereo_cam_define.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv)
{
    if(argc < 10)return 1;
    const char *device = argv[1];
    const int native_en     = atoi(argv[2]) != 0;
    const int native_width  = atoi(argv[3]);
    const int native_height = atoi(argv[4]);
    const int rectify_en     = atoi(argv[5]) != 0;
    const int rectify_width  = atoi(argv[6]);
    const int rectify_height = atoi(argv[7]);
    const int fps = atoi(argv[8]);
    const int odr = atoi(argv[9]);

    dsc_config_t cfg = DSC_CONFIG(device, fps, odr);
    cfg.camera_config.native_vflow_enable = native_en;
    cfg.camera_config.native_output_width  = native_width;
    cfg.camera_config.native_output_height = native_height;
    cfg.camera_config.rectify_vflow_enable = rectify_en;
    cfg.camera_config.rectify_output_width  = rectify_width;
    cfg.camera_config.rectify_output_height = rectify_height;

    dsc_device_t *dev = dsc_create();
    if(dsc_init(dev, &cfg) != DSC_OK){ fprintf(stderr, "init failed\n"); dsc_destroy(dev); return 1; }

    const char *name = dsc_get_eeprom_name(dev);
    if(!name){
        printf("no EEPROM detected\n");
    } else {
        const char *info = dsc_get_eeprom_info(dev);
        printf("eeprom name: %s\n%s\n", name, info ? info : "");
    }

    dsc_deinit(dev);
    dsc_destroy(dev);
    return 0;
}
