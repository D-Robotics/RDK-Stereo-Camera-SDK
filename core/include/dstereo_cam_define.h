/**
 * @file dstereo_cam_define.h
 * @brief Optional preset configurations for supported DSC modules.
 * @brief 受支持 DSC 模组的可选预置配置。
 *
 * Include dstereo_cam.h before this header.
 * 使用本头文件前请先包含 dstereo_cam.h。
 *
 * @warning Preset values may change between SDK releases. This header does not
 *          provide a backward-compatible configuration ABI; use the presets flexibly.
 * @warning 预置值可能随 SDK 版本变化。本头文件不提供向后兼容的配置 ABI，建议开发者灵活使用。
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#ifndef DSTEREO_CAM_DEFINE_H
#define DSTEREO_CAM_DEFINE_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Both streams are enabled by default, without stitching. Output sizes are per eye:
 * 1280x1088 for GS130W and 1088x1280 for other models. Callers may override them.
 * 默认开启两路且不拼接。单目默认出图尺寸：GS130W 为 1280x1088，其他型号为 1088x1280；调用方可以覆盖。 */
#define DSC_CONFIG(device, fps, odr) DSC_CONFIG_PLATFORM(dsc_platform(), device, fps, odr)

#define DSC_CONFIG_PLATFORM(platform, device, fps, odr) \
    strcmp((platform), "RDKX5")   == 0 && strcmp((device), "GS130W")  == 0 ? (dsc_config_t) DSC_CONFIG_RDKX5_GS130W((fps), (odr))  : \
    strcmp((platform), "RDKX5")   == 0 && strcmp((device), "GS130WI") == 0 ? (dsc_config_t) DSC_CONFIG_RDKX5_GS130WI((fps), (odr)) : \
    strcmp((platform), "RDKX5")   == 0 && strcmp((device), "A1")      == 0 ? (dsc_config_t) DSC_CONFIG_RDKX5_A1((fps), (odr)) : \
    strcmp((platform), "RDKX5")   == 0 && strcmp((device), "A1P")     == 0 ? (dsc_config_t) DSC_CONFIG_RDKX5_A1P((fps), (odr)) : \
    strcmp((platform), "RDKX5")   == 0 && strcmp((device), "YG_U211A") == 0 ? (dsc_config_t) DSC_CONFIG_RDKX5_YG_U211A((fps), (odr)) : \
    strcmp((platform), "RDKS100") == 0 && strcmp((device), "GS130W")  == 0 ? (dsc_config_t) DSC_CONFIG_RDKS100_GS130W((fps), (odr))  : \
    strcmp((platform), "RDKS100") == 0 && strcmp((device), "GS130WI") == 0 ? (dsc_config_t) DSC_CONFIG_RDKS100_GS130WI((fps), (odr)) : \
    strcmp((platform), "RDKS100") == 0 && strcmp((device), "A1")      == 0 ? (dsc_config_t) DSC_CONFIG_RDKS100_A1((fps), (odr)) : \
    strcmp((platform), "RDKS100") == 0 && strcmp((device), "A1P")     == 0 ? (dsc_config_t) DSC_CONFIG_RDKS100_A1P((fps), (odr)) : \
    strcmp((platform), "RDKS100") == 0 && strcmp((device), "YG_U211A") == 0 ? (dsc_config_t) DSC_CONFIG_RDKS100_YG_U211A((fps), (odr)) : \
    strcmp((platform), "RDKS600") == 0 && strcmp((device), "GS130W")  == 0 ? (dsc_config_t) DSC_CONFIG_RDKS600_GS130W((fps), (odr))  : \
    strcmp((platform), "RDKS600") == 0 && strcmp((device), "GS130WI") == 0 ? (dsc_config_t) DSC_CONFIG_RDKS600_GS130WI((fps), (odr)) : \
    strcmp((platform), "RDKS600") == 0 && strcmp((device), "A1")      == 0 ? (dsc_config_t) DSC_CONFIG_RDKS600_A1((fps), (odr)) : \
    strcmp((platform), "RDKS600") == 0 && strcmp((device), "A1P")     == 0 ? (dsc_config_t) DSC_CONFIG_RDKS600_A1P((fps), (odr)) : \
    strcmp((platform), "RDKS600") == 0 && strcmp((device), "YG_U211A") == 0 ? (dsc_config_t) DSC_CONFIG_RDKS600_YG_U211A((fps), (odr)) : \
    (fprintf(stderr, "unsupported platform/device: %s %s\n", (platform), (device)), exit(1), (dsc_config_t){0})


#define DSC_CONFIG_RDKX5_GS130W(fps_, odr_) {       \
    .camera_config = {                                                      \
        .bus = {4, 6}, .bus_num = 2,                                        \
        .left_addr = 0x33, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = NULL,                                                \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1280, .native_output_height = 1088,        \
        .rectify_output_width = 1280, .rectify_output_height = 1088,      \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 2, [5] = 0xFF, [6] = 0, [7 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 351, [5] = -1, [6] = 353, [7 ... 31] = -1 },   \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus_num = 0, .addr = 0x68,                                         \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 6}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKX5_GS130WI(fps_, odr_) {      \
    .camera_config = {                                                      \
        .bus = {4, 6}, .bus_num = 2,                                        \
        .left_addr = 0x30, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = NULL,                                                \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1088, .native_output_height = 1280,        \
        .rectify_output_width = 1088, .rectify_output_height = 1280,      \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 2, [5] = 0xFF, [6] = 0, [7 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 351, [5] = -1, [6] = 353, [7 ... 31] = -1 },   \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus = {4, 6}, .bus_num = 2, .addr = 0x68,                          \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 6}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
    .imu_fifo    = { .depth = 1024, .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKX5_A1(fps_, odr_) {           \
    .camera_config = {                                                      \
        .bus = {4, 6}, .bus_num = 2,                                        \
        .left_addr = 0x30, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = NULL,                                                \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1088, .native_output_height = 1280,        \
        .rectify_output_width = 1088, .rectify_output_height = 1280,      \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 2, [5] = 0xFF, [6] = 0, [7 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 351, [5] = -1, [6] = 353, [7 ... 31] = -1 },   \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus_num = 0, .addr = 0x68,                                         \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 6}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKX5_A1P(fps_, odr_) {                \
    .camera_config = {                                                      \
        .bus = {4, 6}, .bus_num = 2,                                        \
        .left_addr = 0x30, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = NULL,                                                \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1088, .native_output_height = 1280,        \
        .rectify_output_width = 1088, .rectify_output_height = 1280,      \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 2, [5] = 0xFF, [6] = 0, [7 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 351, [5] = -1, [6] = 353, [7 ... 31] = -1 },   \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus = {4, 6}, .bus_num = 2, .addr = 0x68,                          \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 6}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
    .imu_fifo    = { .depth = 1024, .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKX5_YG_U211A(fps_, odr_) {                             \
    .camera_config = {                                                      \
        .bus = {6, 4}, .bus_num = 2,                                        \
        .left_addr = 0x33, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = NULL,                                                \
        .native_vflow_enable = true, .rectify_vflow_enable = true,          \
        .native_output_width = 1280, .native_output_height = 1088,          \
        .rectify_output_width = 1280, .rectify_output_height = 1088,        \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 2, [5] = 0xFF, [6] = 0, [7 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 351, [5] = -1, [6] = 353, [7 ... 31] = -1 },   \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus_num = 0, .addr = 0x68,                                         \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 6}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4, .mode = DSC_FIFO_DROP_OLD },               \
}

#define DSC_CONFIG_RDKS100_GS130W(fps_, odr_) {     \
    .camera_config = {                                                      \
        .bus = {1, 2}, .bus_num = 2,                                        \
        .left_addr = 0x33, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = "lib_sc132gs_linear.so",                             \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1280, .native_output_height = 1088,        \
        .rectify_output_width = 1280, .rectify_output_height = 1088,      \
        .bus_mipi_rx    = { [0] = 0xFF, [1] = 0, [2] = 1, [3 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0] = -1, [1] = 502, [2] = 494, [3 ... 31] = -1 }, \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus_num = 0, .addr = 0x68,                                         \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {1, 2}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKS100_GS130WI(fps_, odr_) {    \
    .camera_config = {                                                      \
        .bus = {1, 2}, .bus_num = 2,                                        \
        .left_addr = 0x30, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = "lib_sc132gs_linear.so",                             \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1088, .native_output_height = 1280,        \
        .rectify_output_width = 1088, .rectify_output_height = 1280,      \
        .bus_mipi_rx    = { [0] = 0xFF, [1] = 0, [2] = 1, [3 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0] = -1, [1] = 502, [2] = 494, [3 ... 31] = -1 }, \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus = {1, 2}, .bus_num = 2, .addr = 0x68,                          \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {1, 2}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
    .imu_fifo    = { .depth = 1024, .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKS100_A1(fps_, odr_) {         \
    .camera_config = {                                                      \
        .bus = {1, 2}, .bus_num = 2,                                        \
        .left_addr = 0x30, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = "lib_sc132gs_linear.so",                             \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1088, .native_output_height = 1280,        \
        .rectify_output_width = 1088, .rectify_output_height = 1280,      \
        .bus_mipi_rx    = { [0] = 0xFF, [1] = 0, [2] = 1, [3 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0] = -1, [1] = 502, [2] = 494, [3 ... 31] = -1 }, \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus_num = 0, .addr = 0x68,                                         \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {1, 2}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKS100_A1P(fps_, odr_) {        \
    .camera_config = {                                                      \
        .bus = {1, 2}, .bus_num = 2,                                        \
        .left_addr = 0x30, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = "lib_sc132gs_linear.so",                             \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1088, .native_output_height = 1280,        \
        .rectify_output_width = 1088, .rectify_output_height = 1280,      \
        .bus_mipi_rx    = { [0] = 0xFF, [1] = 0, [2] = 1, [3 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0] = -1, [1] = 502, [2] = 494, [3 ... 31] = -1 }, \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus = {1, 2}, .bus_num = 2, .addr = 0x68,                          \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {1, 2}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
    .imu_fifo    = { .depth = 1024, .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKS100_YG_U211A(fps_, odr_) {                           \
    .camera_config = {                                                      \
        .bus = {1, 2}, .bus_num = 2,                                        \
        .left_addr = 0x33, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = "lib_sc132gs_linear.so",                             \
        .native_vflow_enable = true, .rectify_vflow_enable = true,          \
        .native_output_width = 1280, .native_output_height = 1088,          \
        .rectify_output_width = 1280, .rectify_output_height = 1088,        \
        .bus_mipi_rx    = { [0] = 0xFF, [1] = 0, [2] = 1, [3 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0] = -1, [1] = 502, [2] = 494, [3 ... 31] = -1 }, \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus_num = 0, .addr = 0x68,                                         \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {1, 2}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4, .mode = DSC_FIFO_DROP_OLD },               \
}

#define DSC_CONFIG_RDKS600_GS130W(fps_, odr_) {     \
    .camera_config = {                                                      \
        .bus = {4, 5}, .bus_num = 2,                                        \
        .left_addr = 0x33, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = "lib_sc132gs_linear.so",                             \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1280, .native_output_height = 1088,        \
        .rectify_output_width = 1280, .rectify_output_height = 1088,      \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 4, [5] = 5, [6 ... 31] = 0xFF },  \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 411, [5] = 412, [6 ... 31] = -1 },  \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus_num = 0, .addr = 0x68,                                         \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 5}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKS600_GS130WI(fps_, odr_) {    \
    .camera_config = {                                                      \
        .bus = {4, 5}, .bus_num = 2,                                        \
        .left_addr = 0x30, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = "lib_sc132gs_linear.so",                             \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1088, .native_output_height = 1280,        \
        .rectify_output_width = 1088, .rectify_output_height = 1280,      \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 4, [5] = 5, [6 ... 31] = 0xFF },  \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 411, [5] = 412, [6 ... 31] = -1 },  \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus = {4, 5}, .bus_num = 2, .addr = 0x68,                             \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 5}, .bus_num = 2, .addr = 0x50 },            \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
    .imu_fifo    = { .depth = 1024, .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKS600_A1(fps_, odr_) {         \
    .camera_config = {                                                      \
        .bus = {4, 5}, .bus_num = 2,                                        \
        .left_addr = 0x30, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = "lib_sc132gs_linear.so",                             \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1088, .native_output_height = 1280,        \
        .rectify_output_width = 1088, .rectify_output_height = 1280,      \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 4, [5] = 5, [6 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 411, [5] = 412, [6 ... 31] = -1 }, \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus_num = 0, .addr = 0x68,                                         \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 5}, .bus_num = 2, .addr = 0x50 },            \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKS600_A1P(fps_, odr_) {        \
    .camera_config = {                                                      \
        .bus = {4, 5}, .bus_num = 2,                                        \
        .left_addr = 0x30, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = "lib_sc132gs_linear.so",                             \
        .native_vflow_enable = true, .rectify_vflow_enable = true,              \
        .native_output_width = 1088, .native_output_height = 1280,        \
        .rectify_output_width = 1088, .rectify_output_height = 1280,      \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 4, [5] = 5, [6 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 411, [5] = 412, [6 ... 31] = -1 }, \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus = {4, 5}, .bus_num = 2, .addr = 0x68,                             \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 5}, .bus_num = 2, .addr = 0x50 },            \
    .camera_fifo = { .depth = 4,    .mode = DSC_FIFO_DROP_OLD },            \
    .imu_fifo    = { .depth = 1024, .mode = DSC_FIFO_DROP_OLD },            \
}

#define DSC_CONFIG_RDKS600_YG_U211A(fps_, odr_) {                           \
    .camera_config = {                                                      \
        .bus = {4, 5}, .bus_num = 2,                                        \
        .left_addr = 0x33, .right_addr = 0x32,                              \
        .sensor_width = 1088, .sensor_height = 1280,                        \
        .fps = (fps_), .line_length = 1400, .frame_length = 1500,           \
        .tuning_file = "lib_sc132gs_linear.so",                             \
        .native_vflow_enable = true, .rectify_vflow_enable = true,          \
        .native_output_width = 1280, .native_output_height = 1088,          \
        .rectify_output_width = 1280, .rectify_output_height = 1088,        \
        .bus_mipi_rx    = { [0 ... 3] = 0xFF, [4] = 4, [5] = 5, [6 ... 31] = 0xFF }, \
        .bus_reset_gpio = { [0 ... 3] = -1, [4] = 411, [5] = 412, [6 ... 31] = -1 }, \
        .fsync_camera = DSC_CAMERA_RIGHT_IDX,                               \
    },                                                                      \
    .imu_config = {                                                         \
        .bus_num = 0, .addr = 0x68,                                         \
        .odr_hz = (odr_), .accel_fsr_g = 16, .gyro_fsr_dps = 2000,          \
        .gravity = 9.80665,                                                \
        .bw_sel = 1,                                                        \
    },                                                                      \
    .eeprom_config = { .bus = {4, 5}, .bus_num = 2, .addr = 0x50 },         \
    .camera_fifo = { .depth = 4, .mode = DSC_FIFO_DROP_OLD },               \
}

#endif /* DSTEREO_CAM_DEFINE_H */
