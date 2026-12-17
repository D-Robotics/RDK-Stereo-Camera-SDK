/**
 * @file config.c
 * @brief C implementation of the SDK preset bridge used by the ROS 2 node.
 *
 * This file is compiled as GNU C because the SDK presets use designated-range
 * initializers and compound literals that are not a portable C++ interface.
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "dstereo_cam_define.h"

dsc_config_t dstereo_cam_config_from_define(
  const char * device,
  const char * eeprom_file,
  bool native_enable, uint32_t native_width, uint32_t native_height,
  bool rectify_enable, uint32_t rectify_width, uint32_t rectify_height,
  uint32_t fps, uint32_t odr, int native_layout, int rectify_layout)
{
  dsc_config_t config = DSC_CONFIG(device, fps, odr);

  config.camera_config.native_vflow_enable = native_enable;
  config.camera_config.native_output_width = native_width;
  config.camera_config.native_output_height = native_height;
  config.camera_config.native_stereo_layout = (dsc_stereo_layout_t)native_layout;

  config.camera_config.rectify_vflow_enable = rectify_enable;
  config.camera_config.rectify_output_width = rectify_width;
  config.camera_config.rectify_output_height = rectify_height;
  config.camera_config.rectify_stereo_layout = (dsc_stereo_layout_t)rectify_layout;

  if (eeprom_file != NULL && eeprom_file[0] != '\0') {
    config.eeprom_config.from_file = eeprom_file;
  }

  return config;
}
