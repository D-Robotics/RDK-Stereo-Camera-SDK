# RDK Stereo Camera SDK Core 接口参考

**简体中文** | [English](README.md)

## 1 概述

### 1.1 简介

`core` 是 RDK Stereo Camera SDK 的核心。它用 C/C++ 实现，对外提供 C API，包含 SDK 的全部功能；Python 包和 ROS 2 封装都依赖它。

SDK 采集两路相机视频流和一个 IMU：

- **NATIVE**：原始相机图像（相机旋转安装时会应用安装旋转）。
- **RECTIFY**：立体矫正后的图像；去畸变和立体矫正由 GDC 硬件根据 EEPROM 标定完成。

两路流各自有独立的输出尺寸和双目布局（左右目分开，或 4 种拼接布局）。IMU 通过 FSYNC 与相机时钟同步。

### 1.2 支持的型号与平台

| 型号 | 说明 | RDK X5 | RDK S100 | RDK S600 |
| --- | --- | --- | --- | --- |
| GS130W | 双目 SC132GS，无 IMU，横版 1280×1088，80 mm 基线 | 支持 | 支持 | 支持 |
| GS130WI | 双目 SC132GS，IMU 型号 ICM42688-P，竖版 1088×1280，70 mm 基线 | 支持 | 支持 | 支持 |
| A1 | 无 IMU 的 A1P | 支持 | 支持 | 支持 |
| A1P | 双目 SC132GS，IMU 型号 ICM-42607-C，竖版 1088×1280，70 mm 基线 | 支持 | 支持 | 支持 |

上述相机型号在三个平台上均支持。各型号、各平台的预设定义在 `dstereo_cam_define.h` 中。

## 2 构建与安装

### 2.1 构建

只支持在 [1.2 支持的型号与平台](#12-支持的型号与平台) 中列出的平台硬件上构建。需要以下依赖：

- Horizon 多媒体库（RDK OS 自带）：`libvpf`、`libhbmem`、`libcam`（位于 `/usr/hobot/lib`）
- OpenCV 4（RDK OS 自带）
- TBB
- cJSON（S100 与 S600 平台头文件；RDK OS 自带）
- GNU C/C++ 工具链与 `make`

在 `core` 目录执行 `make <platform>`：

```bash
make RDKX5
```

构建前会打印本次构建的平台和版本供确认；脚本中可设置 `DSC_NO_CONFIRM=1` 跳过确认：

```console
  ──────────────────────────────────────────────────────────────
    RDK Stereo Camera SDK Core
      platform   RDKX5
      version    0.2.0
  ──────────────────────────────────────────────────────────────

    Check that the build platform matches the platform you will run on.

    Build? [Y/n]
```

支持的平台名：`RDKX5`、`RDKS100`、`RDKS600`。不写平台名时默认使用 `RDKX5`。

构建产物：

```text
build/
└── <platform>/                                # 目标文件与依赖文件
out/
├── <platform>/                                # 库、示例程序、诊断工具
└── dstereo-cam_<version>+<platform>_<arch>.deb    # Debian 包
```

### 2.2 安装

```bash
sudo dpkg -i out/dstereo-cam_<version>+<platform>_<arch>.deb
```

安装内容：

- `/usr/include`：`dstereo_cam.h`、`dstereo_cam_define.h`
- `/usr/lib/<multiarch>`：`libdstereocam.a`、`libdstereocam.so*`
- `/usr/bin`：`dsc` 及其辅助工具

验证安装：

```bash
dpkg -s dstereo-cam
```

Python 包和 ROS 2 封装依赖这里安装的库与头文件，因此请先安装 core。

## 3 工具

### 3.1 命令用法

`dsc` 是 SDK 的命令行入口，用法为 `dsc <command> [args]`。

| 命令 | 说明 |
| --- | --- |
| `dsc help` | 显示帮助 |
| `dsc version` | 打印 SDK 版本与构建平台 |
| `dsc detect <target> [-b <bus...>]` | 扫描 I2C 总线与地址 |
| `dsc shell` | 锁定设备配置并进入交互式调试，见 3.2 |

**设备配置**（`dsc shell` 使用）

| 选项 | 含义 |
| --- | --- |
| `-d, --device <model>` | 设备型号，必填：`GS130W`、`GS130WI`、`A1` 或 `A1P` |
| `-n, --native <W>x<H>` | 以该尺寸启用 native 流 |
| `-r, --rectify <W>x<H>` | 以该尺寸启用 rectify 流 |
| `-f, --fps <fps>` | 相机帧率，默认 `30` |
| `-o, --odr <odr>` | IMU 输出速率，默认 `200` Hz |

`--native` 与 `--rectify` 至少提供一个。

**dsc version**

```bash
dsc version
```

打印 SDK 版本与构建平台。

**dsc detect**

```bash
dsc detect <imu|eeprom|camera> [-b <bus...>]
```

- `<target>`：`imu`、`eeprom` 或 `camera`
- `-b`：要扫描的 I2C 总线，默认 `1 2 4 5 6`
- 各目标的地址固定：imu `0x68`、eeprom `0x50`、camera `0x30 0x31 0x32 0x33`

示例：

```bash
dsc detect camera
dsc detect eeprom -b 4 6
dsc detect imu -b 1 2
```

每个命令都支持 `--help`，例如 `dsc detect --help`。

### 3.2 交互式调试（dsc shell）

`dsc shell` 先锁定一份设备配置，然后进入交互式子 shell，后续每条命令都复用这份配置：

```bash
dsc shell -d GS130WI -r 1088x1280
dsc shell -d GS130WI -n 1088x1280 -r 952x1120 -f 30 -o 200
```

选项即 3.1 中的设备配置选项；除 `-d` 和至少一个流选项外都可省略。

相机型号见 [1.2](#12-支持的型号与平台)。输出尺寸受 SDK 限制：PYM 支持 2 的幂次缩小（最多 1/16），其余缩放与旋转由 GDC 完成；宽度和高度必须为偶数。

进入后的界面：

```console
$ dsc shell -d GS130WI -r 1088x1280
dsc-shell>> help
commands:
  help                    show this help
  imu-info                print the detected IMU model and its details
  eeprom-info             print the EEPROM calibration model and its details
  calib-export <dir>      export the calibration as Kalibr YAML into <dir>/<stream>/
  run                     stream the enabled streams, printing the newest data at 50 Hz
  rec -c a:b -i c:d -o d  record index ranges until Ctrl-C, then write them out
  exit | quit             leave the shell
dsc-shell>> exit
```

shell 中每条命令的源码都在 `samples/` 下，既可以由 `dsc shell` 调用，也可以作为独立的 C 示例程序运行。

**imu-info**

打印检测到的 IMU 型号及其参数。

**eeprom-info**

打印 EEPROM 中的标定型号及其内容。

**calib-export &lt;dir&gt;**

把 shell 中每个启用流的标定导出为 Kalibr `camchain.yaml` 与 `imu.yaml`，放在 `<dir>/<stream>/` 下。导出的标定对应各路输出图像，不是原始物理标定。

**run**

持续输出所有启用的流，并以 50 Hz 打印最新的相机帧与 IMU 数据包，直到 Ctrl-C。

**rec**

按索引范围录制数据，Ctrl-C 结束后写出。

```console
rec [-c <from:to>] [-i <from:to>] -o <dir>
```

- `-c`：录制索引在 `[from, to)` 内的相机帧
- `-i`：录制索引在 `[from, to)` 内的 IMU 数据包
- `-o`：输出目录，不存在时创建

索引从 0 开始，统计本次运行开始后该流产生的数据。范围先缓存在内存中，运行结束时写出，因此磁盘不会导致采集丢数据；相机范围受可用内存限制。

录制 shell 中所有启用的流，输出与流拆分方式一致：

```text
<dir>/<stream>/000100_L.nv12, 000100_R.nv12
<dir>/imu.csv                                 index,timestamp_ns,acc_xyz,gyro_xyz,temp,is_fsync
```

文件名中的数字是帧在范围内的索引，因此 `-c 100:110` 会写出 `000100` 到 `000109`。`timestamp_ns` 是相机时钟上的采样时间（纳秒），`is_fsync` 在数据包携带 IMU FSYNC 锚点时 1。

**help / exit**

显示命令列表并退出 shell。

## 4 API 参考

### 4.1 头文件与链接

同时包含两个头文件，并链接 `libdstereocam`：

```c
#include "dstereo_cam.h"
#include "dstereo_cam_define.h"
```

```bash
gcc example.c -ldstereocam -o example
```

`dstereo_cam.h` 声明 API；`dstereo_cam_define.h` 提供相机预设和 `DSC_CONFIG` 宏。安装后的头文件在 `/usr/include`，库在默认链接路径中。

### 4.2 错误码与生命周期

错误码为 `dsc_err_t`：

| 值 | 含义 |
| --- | --- |
| `DSC_OK` | 成功 |
| `DSC_PARAM_ERROR` | 参数或状态非法 |
| `DSC_UNSUPPORTED` | 不支持的流、布局或操作 |
| `DSC_NOT_FOUND` | 未找到设备、EEPROM、IMU 或标定 |
| `DSC_HW_ERROR` | 硬件或 I/O 错误 |
| `DSC_TIMEOUT` | 操作超时 |
| `DSC_THREAD_CLOSED` | 后台采集线程已停止 |

正常的生命周期是 `create -> init -> start -> stop -> deinit -> destroy`：

```c
dsc_device_t *dev = dsc_create();
dsc_err_t err = dsc_init(dev, &config);
if (err == DSC_OK) {
    err = dsc_start(dev);
    /* 在这里读取图像与 IMU */
    dsc_stop(dev);
    dsc_deinit(dev);
}
dsc_destroy(dev);
```

- `dsc_init()` 需要从硬件 EEPROM 或指定的 EEPROM 镜像读取标定。它配置相机和检测到的 IMU，但不启动采集；IMU 探测可选。
- `dsc_start()` 启动采集。检测到 IMU 时会先等待 IMU FSYNC 握手；没有 IMU 时立即启动。重复调用返回 `DSC_PARAM_ERROR`。
- `dsc_stop()` 停止采集并等待后台线程退出；未运行时为空操作，之后可再次调用 `dsc_start()`。
- `dsc_deinit()` 释放所有设备资源，必要时先调用 `dsc_stop()`；句柄仍然有效，可再次初始化。
- `dsc_destroy()` 释放句柄。调用前应先 `dsc_stop()` 或 `dsc_deinit()`；在后台线程仍在运行时销毁句柄属于未定义行为。

### 4.3 配置

`dsc_config_t` 由五部分组成：

| 字段 | 内容 |
| --- | --- |
| `camera_config` | 相机总线与地址、传感器尺寸与时序、效果库、帧率、两路流设置与布局、FSYNC 相机 |
| `imu_config` | IMU 总线与地址、ODR、加速度计/陀螺仪量程、滤波器带宽 |
| `eeprom_config` | EEPROM 总线与地址、可选的原始 `.bin` 镜像文件 |
| `camera_fifo` | 相机帧队列深度与队列满策略 |
| `imu_fifo` | IMU 数据包队列深度与队列满策略 |

**相机配置**（`dsc_camera_config_t`）

- `bus[]` / `bus_num`：相机可用的 I2C 总线，前 `bus_num` 项有效（最多 32）。
- `left_addr`、`right_addr`：左右目相机的 I2C 地址。
- `bus_mipi_rx[]`、`bus_reset_gpio[]`：与 `bus[]` 同下标的映射；`0xFF` / `-1` 表示未配置。
- `sensor_width`、`sensor_height`、`line_length`、`frame_length`：传感器时序。
- `tuning_file`：ISP 效果库名称或路径。`NULL` 表示不加载（相机后端会映射成 `disable`）；平台预设对 S100/S600 选择效果库，对 X5 使用 `NULL`。
- `fps`：输出帧率。
- `native_vflow_enable`、`native_output_width`、`native_output_height`、`native_stereo_layout`：native 流设置。
- `rectify_vflow_enable`、`rectify_output_width`、`rectify_output_height`、`rectify_stereo_layout`：rectify 流设置。
- `fsync_camera`：IMU FSYNC 信号挂载在哪一目的 LPWM 上。

**IMU 配置**（`dsc_imu_config_t`）

- `bus[]` / `bus_num`：IMU 可用的 I2C 总线；`bus_num = 0` 表示禁用 IMU 探测。
- `addr`：IMU 的 I2C 地址。
- `odr_hz`：输出速率，单位 Hz（例如 200 或 500）。
- `accel_fsr_g`、`gyro_fsr_dps`：加速度计与陀螺仪量程。
- `bw_sel`：加速度计/陀螺仪共用的 UI 滤波器带宽选择；详见 `dsc_get_imu_info()`。

**EEPROM 配置**（`dsc_eeprom_config_t`）

- `bus[]` / `bus_num`：EEPROM 可用的 I2C 总线；`bus_num = 0` 表示禁用探测。
- `addr`：EEPROM 的 I2C 地址（通常为 `0x50`）。
- `from_file`：可选的原始 `.bin` EEPROM 镜像；文件偏移 N 处的字节即 EEPROM 地址 N 处的字节。`NULL` 或 `""` 表示仍从 I2C EEPROM 读取。

**FIFO 配置**（`dsc_fifo_config_t`）

- `depth`：保留的数据条数。
- `mode`：队列满时，`DSC_FIFO_DROP_OLD` 丢弃最旧数据，`DSC_FIFO_DROP_NEW` 拒绝新数据。

**预设**

`DSC_CONFIG(device, fps, odr)` 会根据库编译时确定的平台（`dsc_platform()`）和给定型号展开预设。预设会填满所有字段；可在返回的 `dsc_config_t` 上修改尺寸、布局等：

```c
dsc_config_t cfg = DSC_CONFIG("A1P", 30, 200);
cfg.camera_config.native_output_width = 544;
cfg.camera_config.native_output_height = 448;
cfg.camera_config.rectify_output_width = 544;
cfg.camera_config.rectify_output_height = 448;
cfg.camera_config.rectify_stereo_layout = DSC_STEREO_LAYOUT_NONE;
```

### 4.4 启动与停止数据流

```c
dsc_err_t dsc_start(dsc_device_t *dev);
void      dsc_stop(dsc_device_t *dev);
```

`dsc_start()` 启动所有启用的流和 IMU 采集；`dsc_stop()` 停止它们并回收后台线程。两路流与 IMU 一起启动、一起停止。

### 4.5 读取图像

图像以 NV12 格式返回：

```c
typedef struct dsc_image_nv12_s{
    uint8_t *data;        /* Y 平面后跟交错 UV；用 free() 释放 */
    uint32_t width, height;
    uint64_t timestamp_ns;
}dsc_image_nv12_t;
```

按流的双目布局选择读取函数：

| 函数 | 布局 | 结果 |
| --- | --- | --- |
| `dsc_get_frame_nv12(dev, vflow_type, &left, &right)` | 任意 | 左右目分开的图像 |
| `dsc_get_stereo_frame_nv12(dev, vflow_type, &image)` | 非 `DSC_STEREO_LAYOUT_NONE` | 一帧拼接图像 |

```c
size_t dsc_available_frames(dsc_device_t *dev, dsc_vflow_type_t vflow_type);
size_t dsc_available_stereo_frames(dsc_device_t *dev, dsc_vflow_type_t vflow_type);

dsc_err_t dsc_get_frame_nv12(
    dsc_device_t *dev, dsc_vflow_type_t vflow_type,
    dsc_image_nv12_t *image_left, dsc_image_nv12_t *image_right);
dsc_err_t dsc_get_stereo_frame_nv12(
    dsc_device_t *dev, dsc_vflow_type_t vflow_type, dsc_image_nv12_t *image);
```

- `vflow_type` 为 `DSC_VFLOW_TYPE_NATIVE` 或 `DSC_VFLOW_TYPE_RECTIFY`。
- 两个读取函数都是非阻塞的；先用对应的 `dsc_available_*` 查询，计数为 0 表示当前没有排队帧。队列为空时读取返回 `DSC_TIMEOUT`；流未启用时返回 `DSC_PARAM_ERROR`。
- 成功时，返回的每个 `data` 指针归调用方所有，必须用 `free()` 释放。
- `timestamp_ns` 是相机时钟上的采集时间戳。
- `dsc_get_stereo_frame_nv12()` 要求 stitch 布局不为 `DSC_STEREO_LAYOUT_NONE`，否则返回 `DSC_PARAM_ERROR`。
- 布局：`NONE`、`LEFT_RIGHT`、`RIGHT_LEFT`、`TOP_BOTTOM`、`BOTTOM_TOP`。水平布局宽度翻倍、高度不变；垂直布局高度翻倍、宽度不变。

### 4.6 读取 IMU 数据

```c
typedef struct dsc_imu_packet_s{
    float accel[3];       /* m/s^2 */
    float gyro[3];        /* rad/s */
    float temp;           /* 摄氏度 */
    bool  is_fsync;       /* 该采样携带 IMU FSYNC 锚点时 true */
    uint64_t timestamp_ns;
}dsc_imu_packet_t;
```

```c
size_t    dsc_available_imu(dsc_device_t *dev);
dsc_err_t dsc_get_imu_packet(dsc_device_t *dev, dsc_imu_packet_t *out);
const char *dsc_get_imu_name(dsc_device_t *dev);
const char *dsc_get_imu_info(dsc_device_t *dev);
```

- `dsc_available_imu()` 返回当前队列深度；0 表示没有 IMU 或当前没有排队数据。
- `dsc_get_imu_packet()` 为非阻塞；队列为空时返回 `DSC_TIMEOUT`，没有可用 IMU 时返回 `DSC_PARAM_ERROR`。
- `timestamp_ns` 在相机时钟上，已扣除已知的 IMU 滤波延迟。
- `dsc_get_imu_name()` 与 `dsc_get_imu_info()` 返回静态字符串；未检测到 IMU 时返回 `NULL`。

### 4.7 标定与外参

```c
typedef enum dsc_dist_model_e{
    DSC_DIST_PINHOLE, /* [k1,k2,p1,p2,k3,k4,k5,k6] */
    DSC_DIST_FISHEYE, /* [k1,k2,k3,k4,0,0,0,0] */
}dsc_dist_model_t;

typedef struct dsc_camera_intrinsics_s{
    double fx, fy, cx, cy;
    double K[9], dist_coeffs[8];
    dsc_dist_model_t dist_model;
}dsc_camera_intrinsics_t;

typedef struct dsc_calibration_s{
    dsc_imu_intrinsics_t imu;
    dsc_camera_intrinsics_t camera_right;
    dsc_camera_intrinsics_t camera_left;
    double camera_right_R[9], camera_right_T[3];
    double camera_left_R[9], camera_left_T[3];
    double imu_R[9], imu_T[3];
    int camera_install_angle;
}dsc_calibration_t;
```

矩阵均按行主序存储。外参把传感器坐标变换到参考系：`p_reference = R * p_sensor + T`。初始参考系由 EEPROM 格式决定。

- `dsc_get_physical_calibration()` 返回物理双目和 IMU 的原始标定副本。标定在初始化时从硬件 EEPROM 或 `eeprom_config.from_file` 指定的原始镜像读取，与启用哪路流无关，也不受 `dsc_convert_calibration()` 影响。
- 处理输出图像时，用 `dsc_get_calibration()` 查询对应流的标定。`NATIVE` 内参对应裁剪、缩放后的输出；`RECTIFY` 给出同一参考系下虚拟平行双目的内外参。查询未启用的流会返回 `DSC_PARAM_ERROR`。

```c
dsc_err_t dsc_get_camera_intrinsics(
    dsc_device_t *dev, dsc_vflow_type_t vflow_type,
    dsc_camera_index_t cam_idx, dsc_camera_intrinsics_t *intrinsics);
dsc_err_t dsc_get_imu_intrinsics(
    dsc_device_t *dev, dsc_imu_intrinsics_t *intrinsics);
dsc_err_t dsc_get_calibration(
    dsc_device_t *dev, dsc_vflow_type_t vflow_type,
    dsc_calibration_t *calibration);
dsc_err_t dsc_get_physical_calibration(
    dsc_device_t *dev, dsc_calibration_t *calibration);
dsc_err_t dsc_get_relative_R(
    dsc_device_t *dev, dsc_vflow_type_t vflow_type,
    dsc_reference_frame_t from_frame, dsc_reference_frame_t to_frame, double *R);
dsc_err_t dsc_get_relative_T(
    dsc_device_t *dev, dsc_vflow_type_t vflow_type,
    dsc_reference_frame_t from_frame, dsc_reference_frame_t to_frame, double *T);
dsc_err_t dsc_convert_calibration(
    dsc_device_t *dev, dsc_vflow_type_t vflow_type,
    dsc_reference_frame_t ref_frame, const double ref_R[9], const double ref_T[3]);
const char *dsc_get_eeprom_name(dsc_device_t *dev);
const char *dsc_get_eeprom_info(dsc_device_t *dev);
```

- 标定查询在 `dsc_init()` 之后有效，无论采集正在运行还是空闲。
- `cam_idx` 为 `DSC_CAMERA_LEFT_IDX` 或 `DSC_CAMERA_RIGHT_IDX`。
- `dsc_get_relative_R()` / `dsc_get_relative_T()` 返回 `p_to = R * p_from + T`；参考系为 `DSC_REF_CAMERA_RIGHT`、`DSC_REF_CAMERA_LEFT` 和 `DSC_REF_IMU`。
- `dsc_convert_calibration()` 把指定设备的位姿设为 `(ref_R, ref_T)`，并对该流其余位姿应用同一刚体变换，保持相对位姿不变。它只影响该流后续的标定与外参查询；另一路流、输出图像和矫正网格不变。重新初始化后此次转换不再保留。
- `dsc_get_eeprom_name()` / `dsc_get_eeprom_info()` 返回静态字符串；未检测到受支持的 EEPROM 时返回 `NULL`。
- `camera_install_angle` 是安装旋转角度（90 的倍数）。

### 4.8 版本与平台信息

```c
const char *dsc_version(void);   /* 例如 "0.2.0"；静态分配，请勿释放 */
const char *dsc_platform(void);  /* 例如 "RDKX5"、"RDKS100"、"RDKS600" */
```

### 4.9 完整示例

```c
#include "dstereo_cam.h"
#include "dstereo_cam_define.h"
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    dsc_config_t cfg = DSC_CONFIG("A1P", 30, 200);
    cfg.camera_config.native_output_width = 544;
    cfg.camera_config.native_output_height = 448;
    cfg.camera_config.rectify_vflow_enable = false;

    dsc_device_t *dev = dsc_create();
    if (dsc_init(dev, &cfg) != DSC_OK) {
        fprintf(stderr, "init failed\n");
        dsc_destroy(dev);
        return 1;
    }
    if (dsc_start(dev) != DSC_OK) {
        fprintf(stderr, "start failed\n");
        dsc_deinit(dev);
        dsc_destroy(dev);
        return 1;
    }

    while (dsc_available_frames(dev, DSC_VFLOW_TYPE_NATIVE) == 0) {
        /* wait for a frame pair */
    }
    dsc_image_nv12_t left, right;
    if (dsc_get_frame_nv12(dev, DSC_VFLOW_TYPE_NATIVE, &left, &right) == DSC_OK) {
        printf("left %ux%u ts=%llu; right %ux%u ts=%llu\n",
               left.width, left.height, (unsigned long long)left.timestamp_ns,
               right.width, right.height, (unsigned long long)right.timestamp_ns);
        free(left.data);
        free(right.data);
    }

    dsc_stop(dev);
    dsc_deinit(dev);
    dsc_destroy(dev);
    return 0;
}
```

更完整的程序见 [samples/](samples/)，包括 `dsc` 前端、帧录制与标定导出。
