/**
 * @file dsc-run.c
 * @brief Stream the camera and the IMU and print the newest data of each
 * @brief 流式采集相机与 IMU 数据，并打印各自最新的数据
 *
 * usage: dsc-run <device> <native_en> <native_width> <native_height>
 *                <rectify_en> <rectify_width> <rectify_height> <fps> <odr>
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
 * See the LICENSE file in the project root for full license text.
 */
#include "dstereo_cam.h"
#include "dstereo_cam_define.h"

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define CAM_WINDOW 10
#define IMU_WINDOW 100
#define PRINT_US   20000
#define MAX_STREAMS 2

static volatile sig_atomic_t stop = 0;
static void on_sigint(int sig){(void)sig; stop = 1;}

static uint64_t now_us(void);
static double cam_fps(uint64_t ts);
static double imu_odr(uint64_t ts);
static void print_block(const dsc_vflow_type_t *types, int ntypes,
                        const uint64_t *cam_idx, const double *fps,
                        const uint64_t *timestamp_left, const uint64_t *timestamp_right,
                        uint64_t imu_idx, double odr, const dsc_imu_packet_t *imu);

int main(int argc, char **argv)
{
    if(argc < 10)return 1;
    signal(SIGINT, on_sigint);

    dsc_config_t cfg = DSC_CONFIG(argv[1], atoi(argv[8]), atoi(argv[9]));
    cfg.camera_config.native_vflow_enable = atoi(argv[2]) != 0;
    cfg.camera_config.native_output_width  = atoi(argv[3]);
    cfg.camera_config.native_output_height = atoi(argv[4]);
    cfg.camera_config.rectify_vflow_enable = atoi(argv[5]) != 0;
    cfg.camera_config.rectify_output_width  = atoi(argv[6]);
    cfg.camera_config.rectify_output_height = atoi(argv[7]);

    dsc_vflow_type_t types[MAX_STREAMS] = {
        DSC_VFLOW_TYPE_NATIVE, DSC_VFLOW_TYPE_RECTIFY,
    };
    int ntypes = 0;
    for(int i = 0; i < MAX_STREAMS; i++){
        const dsc_vflow_type_t type = types[i];
        const bool enabled = type == DSC_VFLOW_TYPE_NATIVE
                                 ? cfg.camera_config.native_vflow_enable != 0
                                 : cfg.camera_config.rectify_vflow_enable != 0;
        if(enabled)types[ntypes++] = type;
    }

    /* Create Device Handle */
    /* 创建设备句柄 */
    dsc_device_t *dev = dsc_create();

    /* Init Device and Start DataFlow */
    /* 初始化设备并启动数据流 */
    int ret = 0;
    if(dsc_init(dev, &cfg) != DSC_OK || dsc_start(dev) != DSC_OK){
        fprintf(stderr, "init/start failed\n");
        ret = 1; goto out;
    }

    dsc_imu_packet_t imu_data = {0};
    uint64_t cam_idx[MAX_STREAMS] = {0, 0};
    double fps[MAX_STREAMS] = {0, 0};
    uint64_t timestamp_left[MAX_STREAMS] = {0, 0};
    uint64_t timestamp_right[MAX_STREAMS] = {0, 0};
    double odr = 0;
    uint64_t imu_idx = 0;

    /* Get data */
    /* 获取数据 */
    while(!stop){
        for(int i = 0; i < ntypes; i++){
            dsc_image_nv12_t left_image, right_image;
            while(dsc_get_frame_nv12(dev, types[i], &left_image, &right_image) == DSC_OK){
                fps[i] = cam_fps(left_image.timestamp_ns);
                timestamp_left[i] = left_image.timestamp_ns;
                timestamp_right[i] = right_image.timestamp_ns;
                cam_idx[i]++;
                free(left_image.data), free(right_image.data);   /* the buffer is ours to free 缓冲区由我们释放 */
            }
        }
        dsc_imu_packet_t p;
        while(dsc_get_imu_packet(dev, &p) == DSC_OK){
            odr = imu_odr(p.timestamp_ns);
            imu_data = p;
            imu_idx++;
        }

        print_block(types, ntypes, cam_idx, fps, timestamp_left, timestamp_right,
                    imu_idx, odr, &imu_data);
        usleep(1000);
    }

out:
    dsc_stop(dev);
    dsc_deinit(dev);
    dsc_destroy(dev);
    return ret;
}

static double cam_fps(uint64_t ts)
{
    static uint64_t ring[CAM_WINDOW];
    static size_t pos, n;

    ring[pos] = ts;
    pos = (pos + 1) % CAM_WINDOW;
    if(++n < CAM_WINDOW)return 0.0;

    const uint64_t first = ring[pos], last = ring[(pos + CAM_WINDOW - 1) % CAM_WINDOW];
    return (last > first) ? (double)(CAM_WINDOW - 1) * 1e9 / (double)(last - first) : 0.0;
}

static double imu_odr(uint64_t ts)
{
    static uint64_t ring[IMU_WINDOW];
    static size_t pos, n;

    ring[pos] = ts;
    pos = (pos + 1) % IMU_WINDOW;
    if(++n < IMU_WINDOW)return 0.0;

    const uint64_t first = ring[pos], last = ring[(pos + IMU_WINDOW - 1) % IMU_WINDOW];
    return (last > first) ? (double)(IMU_WINDOW - 1) * 1e9 / (double)(last - first) : 0.0;
}

static uint64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000 + (uint64_t)ts.tv_nsec / 1000;
}

static void print_block(const dsc_vflow_type_t *types, int ntypes,
                        const uint64_t *cam_idx, const double *fps,
                        const uint64_t *timestamp_left, const uint64_t *timestamp_right,
                        uint64_t imu_idx, double odr, const dsc_imu_packet_t *imu)
{
    static uint64_t next_print = 0;
    const uint64_t now = now_us();
    if(now < next_print)return;
    next_print += PRINT_US;
    if(next_print <= now)next_print = now + PRINT_US;

    /* both rates need a full window, so they stay "--" until it has filled */
    /* 两个速率都需要攒满一个窗口，因此在窗口填满之前一直显示 "--" */
    char odr_s[16] = "    --";
    if(imu_idx >= IMU_WINDOW)snprintf(odr_s, sizeof(odr_s), "%6.2f", odr);

    char lines[MAX_STREAMS + 1][288];
    size_t width = 0;

    for(int i = 0; i < ntypes; i++){
        const char *name = types[i] == DSC_VFLOW_TYPE_NATIVE ? "native" : "rectify";
        char fps_s[16] = "    --";
        if(cam_idx[i] >= CAM_WINDOW)snprintf(fps_s, sizeof(fps_s), "%6.2f", fps[i]);

        if(cam_idx[i])
            snprintf(lines[i], sizeof(lines[i]),
                     "Camera  [%s | ID: %llu | fps: %s | Left timestamp: %.6f s | Right timestamp: %.6f s]",
                     name, (unsigned long long)cam_idx[i] - 1, fps_s,
                     timestamp_left[i] / 1e9, timestamp_right[i] / 1e9);
        else
            snprintf(lines[i], sizeof(lines[i]), "Camera  [%s | no frame yet]", name);

        const size_t len = strlen(lines[i]);
        if(len > width)width = len;
    }

    snprintf(lines[ntypes], sizeof(lines[ntypes]),
             "IMU     [ID: %llu | odr: %s Hz | Timestamp: %.6f s | Accel %+7.2f %+7.2f %+7.2f m/s^2 | "
             "Gyro %+8.3f %+8.3f %+8.3f rad/s | Temp %+5.1f C]",
             (unsigned long long)(imu_idx ? imu_idx - 1 : 0), odr_s,
             imu_idx ? imu->timestamp_ns / 1e9 : 0.0,
             imu->accel[0], imu->accel[1], imu->accel[2],
             imu->gyro[0], imu->gyro[1], imu->gyro[2], imu->temp);
    if(!imu_idx)
        snprintf(lines[ntypes], sizeof(lines[ntypes]), "IMU     [no packet yet]");

    const size_t imu_len = strlen(lines[ntypes]);
    if(imu_len > width)width = imu_len;

    for(size_t i = 0; i < width; i++)putchar('-');
    for(int i = 0; i <= ntypes; i++)printf("\n%s", lines[i]);
    putchar('\n');
}
