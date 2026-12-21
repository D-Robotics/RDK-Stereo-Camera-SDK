/**
 * @file dsc-rec.c
 * @brief Record camera frames and IMU packets into index ranges
 * @brief 把相机帧与 IMU 数据包按索引区间录制下来
 *
 * usage: dsc-rec <device> <native_en> <native_width> <native_height>
 *                <rectify_en> <rectify_width> <rectify_height> <fps> <odr>
 *                <vflow_type> <cam_from> <cam_to> <imu_from> <imu_to> <dir>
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
 *   <vflow_type>     which stream to record: native | rectify | all
 *   <cam_from>, <cam_to>  half-open camera index range [from, to) to keep,
 *                         from = -1 records no camera frames
 *   <imu_from>, <imu_to>  the same for IMU packets
 *   <dir>            output directory, created when missing; frames land in
 *                    <dir>/native and/or <dir>/rectify, the IMU in <dir>/imu.csv
 *
 * This file is part of RDK Stereo Camera SDK (https://github.com/D-Robotics/RDK-Stereo-Camera-SDK).
 * Copyright (c) 2026 D-Robotics.
 * SPDX-License-Identifier: MIT
 * See the LICENSE file in the project root for the full license text.
 */
#include "dstereo_cam.h"
#include "dstereo_cam_define.h"

#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define MAX_FRAMES 512   /* the kept range lives in RAM: ~2 GiB at 1088x1280 stereo 保留的区间常驻内存：1088x1280 双目约 2 GiB */
#define REPORT_US  1000000
#define MAX_STREAMS 2

static volatile sig_atomic_t stop = 0;
static void on_sigint(int sig){(void)sig; stop = 1;}

static uint64_t now_us(void);
static void mkdir_p(const char *path);
static void report(uint64_t t0, const bool *keep_cam, const size_t *ncam, size_t cam_cap,
                   bool keep_imu, size_t nimu, size_t imu_cap);
static bool get_frame(dsc_device_t *dev, dsc_vflow_type_t vflow_type, dsc_image_nv12_t f[2]);
static void save_frame(const char *dir, const char *stream, long index, const char *suffix,
                       const dsc_image_nv12_t *image);
static void save_imu(const char *dir, long from, const dsc_imu_packet_t *imu, size_t n);

int main(int argc, char **argv)
{
    if(argc < 16)return 1;
    signal(SIGINT, on_sigint);

    const char *device = argv[1];
    const long cam_from = atol(argv[11]), cam_to = atol(argv[12]);
    const long imu_from = atol(argv[13]), imu_to = atol(argv[14]);
    const char *dir = argv[15];
    const bool keep_cam = (cam_from >= 0), keep_imu = (imu_from >= 0);

    if(!keep_cam && !keep_imu){
        fprintf(stderr, "nothing to record\n");
        return 1;
    }
    if(keep_cam && cam_to - cam_from > MAX_FRAMES){
        fprintf(stderr, "camera range is %ld frames, the limit is %d\n", cam_to - cam_from, MAX_FRAMES);
        return 1;
    }

    /* Pick the streams to record from <vflow_type>, then require them to be enabled. */
    /* 按 <vflow_type> 选出要录的流，并要求它们在配置中已启用。 */
    const bool all = !strcmp(argv[10], "all");
    const bool want_native = all || !strcmp(argv[10], "native");
    const bool want_rectify = all || !strcmp(argv[10], "rectify");
    if(!want_native && !want_rectify){
        fprintf(stderr, "vflow_type must be native, rectify or all\n");
        return 1;
    }
    if((want_native && atoi(argv[2]) == 0) || (want_rectify && atoi(argv[5]) == 0)){
        fprintf(stderr, "vflow_type selects a stream that is not enabled\n");
        return 1;
    }

    dsc_vflow_type_t types[MAX_STREAMS];
    int ntypes = 0;
    if(want_native)types[ntypes++] = DSC_VFLOW_TYPE_NATIVE;
    if(want_rectify)types[ntypes++] = DSC_VFLOW_TYPE_RECTIFY;

    dsc_config_t cfg = DSC_CONFIG(device, atoi(argv[8]), atoi(argv[9]));
    cfg.camera_config.native_vflow_enable = atoi(argv[2]) != 0;
    cfg.camera_config.native_output_width  = atoi(argv[3]);
    cfg.camera_config.native_output_height = atoi(argv[4]);
    cfg.camera_config.rectify_vflow_enable = atoi(argv[5]) != 0;
    cfg.camera_config.rectify_output_width  = atoi(argv[6]);
    cfg.camera_config.rectify_output_height = atoi(argv[7]);

    const size_t cam_cap = keep_cam ? (size_t)(cam_to - cam_from) : 0;
    const size_t imu_cap = keep_imu ? (size_t)(imu_to - imu_from) : 0;
    dsc_image_nv12_t (*cam[MAX_STREAMS])[2] = {NULL, NULL};
    for(int i = 0; i < ntypes; i++)
        if(cam_cap)cam[i] = calloc(cam_cap, sizeof(*cam[i]));
    dsc_imu_packet_t *imu = imu_cap ? calloc(imu_cap, sizeof(*imu)) : NULL;
    for(int i = 0; i < ntypes; i++)
        if(cam_cap && cam[i] == NULL){ fprintf(stderr, "out of memory\n"); return 1; }
    if(imu_cap && imu == NULL){
        fprintf(stderr, "out of memory\n");
        return 1;
    }
    size_t ncam[MAX_STREAMS] = {0, 0};
    size_t nimu = 0;

    mkdir_p(dir);
    char cam_dir[512];
    for(int i = 0; i < ntypes; i++){
        const char *name = types[i] == DSC_VFLOW_TYPE_NATIVE ? "native" : "rectify";
        snprintf(cam_dir, sizeof(cam_dir), "%s/%s", dir, name);
        if(keep_cam)mkdir_p(cam_dir);
    }

    /* Create Device Handle */
    /* 创建设备句柄 */
    dsc_device_t *dev = dsc_create();

    /* Init Device and Start DataFlow */
    /* 初始化设备并启动数据流 */
    int ret = 0;
    if(dsc_init(dev, &cfg) != DSC_OK || dsc_start(dev) != DSC_OK){
        fprintf(stderr, "init or start failed\n");
        ret = 1; goto out;
    }

    printf("recording into %s: cam [%ld, %ld), imu [%ld, %ld)\n", dir, cam_from, cam_to,
           imu_from, imu_to);

    const uint64_t t0 = now_us();
    uint64_t cam_idx[MAX_STREAMS] = {0, 0};
    uint64_t imu_idx = 0;

    /* Get data */
    /* 获取数据 */
    while(!stop){
        dsc_image_nv12_t f[2];
        for(int i = 0; i < ntypes; i++){
            while(get_frame(dev, types[i], f)){
                const uint64_t index = cam_idx[i]++;
                const bool keep_cam = cam_from >= 0;
                if(keep_cam && index >= (uint64_t)cam_from && index < (uint64_t)cam_to){
                    cam[i][ncam[i]][0] = f[0];
                    cam[i][ncam[i]][1] = f[1];
                    ncam[i]++;
                } else {
                    free(f[0].data), free(f[1].data);   /* the buffer is ours to free 缓冲区由我们释放 */
                }
            }
        }
        dsc_imu_packet_t p;
        while(dsc_get_imu_packet(dev, &p) == DSC_OK){
            const uint64_t i = imu_idx++;
            if(keep_imu && i >= (uint64_t)imu_from && i < (uint64_t)imu_to)imu[nimu++] = p;
        }

        report(t0, (const bool[MAX_STREAMS]){keep_cam, keep_cam}, ncam, cam_cap, keep_imu, nimu, imu_cap);
        usleep(1000);
    }

    /* release the device before the write, so it is not held while the files go out */
    /* 在写文件之前先释放设备，这样写文件期间不会一直占用设备 */
    dsc_stop(dev);
    dsc_deinit(dev);
    dsc_destroy(dev);
    dev = NULL;   /* out: only tears the device down when init/start failed 仅在 init/start 失败时才销毁设备 */
    printf("\nrecorded for %.3fs: kept %zu camera frames and %zu imu packets\n",
           (double)(now_us() - t0) / 1e6, ncam[0], nimu);

    /* the kept items are a contiguous run, so entry i is <range>_from + i */
    /* 保留的数据项是连续的一段，因此第 i 项对应 <range>_from + i */
    for(int i = 0; i < ntypes; i++){
        const char *name = types[i] == DSC_VFLOW_TYPE_NATIVE ? "native" : "rectify";
        for(size_t k = 0; k < ncam[i]; k++)
            for(int e = 0; e < 2; e++){
                save_frame(dir, name, cam_from + (long)k, e ? "_R" : "_L", &cam[i][k][e]);
                free(cam[i][k][e].data);
            }
        if(keep_cam)printf("wrote %s/%s: %zu frames\n", dir, name, ncam[i]);
    }
    if(keep_imu)save_imu(dir, imu_from, imu, nimu);

out:
    if(dev != NULL){
        dsc_deinit(dev);
        dsc_destroy(dev);
    }
    for(int i = 0; i < ntypes; i++)free(cam[i]);
    free(imu);
    return ret;
}

/* pull one frame pair, left in f[0] and right in f[1] */
/* 取一帧图像对，左目放 f[0]，右目放 f[1] */
static bool get_frame(dsc_device_t *dev, dsc_vflow_type_t vflow_type, dsc_image_nv12_t f[2])
{
    return dsc_get_frame_nv12(dev, vflow_type, &f[0], &f[1]) == DSC_OK;
}

static uint64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000 + (uint64_t)ts.tv_nsec / 1000;
}

static void mkdir_p(const char *path)
{
    char tmp[512];
    snprintf(tmp, sizeof(tmp), "%s", path);

    for(char *p = tmp + 1; *p != '\0'; p++){
        if(*p != '/')continue;
        *p = '\0';
        mkdir(tmp, 0777);
        *p = '/';
    }
    mkdir(tmp, 0777);
}

static void report(uint64_t t0, const bool *keep_cam, const size_t *ncam, size_t cam_cap,
                   bool keep_imu, size_t nimu, size_t imu_cap)
{
    static uint64_t next_report = 0;
    const uint64_t now = now_us();
    if(now < next_report)return;
    next_report += REPORT_US;
    if(next_report <= now)next_report = now + REPORT_US;

    printf("[%6.1fs] ", (double)(now - t0) / 1e6);
    for(int i = 0; i < MAX_STREAMS; i++)
        if(keep_cam[i])printf("cam%d %zu/%zu   ", i, ncam[i], cam_cap);
    if(keep_imu)printf("imu %zu/%zu", nimu, imu_cap);
    printf("\n");
}

static void save_frame(const char *dir, const char *stream, long index, const char *suffix,
                       const dsc_image_nv12_t *image)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/%s/%06ld%s.nv12", dir, stream, index, suffix);

    if(image->data == NULL)return;

    FILE *f = fopen(path, "wb");
    if(f == NULL){
        fprintf(stderr, "cannot open %s\n", path);
        return;
    }
    fwrite(image->data, 1, (size_t)image->width * image->height * 3 / 2, f);
    fclose(f);
}

static void save_imu(const char *dir, long from, const dsc_imu_packet_t *imu, size_t n)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/imu.csv", dir);

    FILE *f = fopen(path, "w");
    if(f == NULL){
        fprintf(stderr, "cannot open %s\n", path);
        return;
    }

    fprintf(f, "index,timestamp_ns,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z,temp,is_fsync\n");
    for(size_t i = 0; i < n; i++)
        fprintf(f, "%ld,%llu,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f,%d\n", from + (long)i,
                (unsigned long long)imu[i].timestamp_ns, imu[i].accel[0], imu[i].accel[1],
                imu[i].accel[2], imu[i].gyro[0], imu[i].gyro[1], imu[i].gyro[2],
                imu[i].temp, imu[i].is_fsync);
    fclose(f);

    printf("wrote %s: %zu packets\n", path, n);
}
