/**
 * @file config.h
 * @brief C bridge for creating SDK preset configurations from the ROS 2 node.
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */

#ifndef DSC_CAMERA_CONFIG_H_
#define DSC_CAMERA_CONFIG_H_

#include <stdbool.h>
#include <stdint.h>

#include "dstereo_cam.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Build a platform preset and apply the requested stream configuration.
 *
 * This C function isolates the GNU C initializer macros in dstereo_cam_define.h from
 * the C++ ROS 2 node.
 *
 * @param[in] device SDK device-model string, such as "GS130WI" or "GS130W".
 * @param[in] eeprom_file Optional .bin EEPROM image; empty or null reads the hardware EEPROM.
 * @param[in] native_enable Enable the native stream.
 * @param[in] native_width Native stream output width per eye, in pixels.
 * @param[in] native_height Native stream output height per eye, in pixels.
 * @param[in] rectify_enable Enable the rectify stream.
 * @param[in] rectify_width Rectify stream output width per eye, in pixels.
 * @param[in] rectify_height Rectify stream output height per eye, in pixels.
 * @param[in] fps Camera frame rate in frames per second.
 * @param[in] odr IMU output data rate in Hz.
 * @param[in] native_layout dsc_stereo_layout_t value for the native stream.
 * @param[in] rectify_layout dsc_stereo_layout_t value for the rectify stream.
 * @return A complete SDK configuration value.
 *
 * @note Unsupported platform/model pairs follow DSC_CONFIG() semantics and
 *       terminate the process after printing an error.
 */
dsc_config_t dstereo_cam_config_from_define(
  const char * device,
  const char * eeprom_file,
  bool native_enable, uint32_t native_width, uint32_t native_height,
  bool rectify_enable, uint32_t rectify_width, uint32_t rectify_height,
  uint32_t fps, uint32_t odr, int native_layout, int rectify_layout);

#ifdef __cplusplus
}
#endif

#endif  // DSC_CAMERA_CONFIG_H_
