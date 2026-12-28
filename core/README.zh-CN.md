# RDK Stereo Camera SDK Core 接口参考

**简体中文** | [English](README.md)

[构建与安装](#2-构建与安装) · [命令行工具](#3-工具) · [C API](#4-api-参考) · [完整 C 示例](#49-完整示例)

## 1 概述

### 1.1 简介

`core` 提供双目采集库 `libdstereocam` 和命令行工具 `dsc`。Python 包和 ROS 2 节点都通过这套 C API 访问相机。

同一对相机可以同时输出两路 NV12 图像，也可以只启用其中一路。**每一路都包含左目和右目**，宽高均按单目设置。

- **Native（原生流）**：保留镜头畸变，不做立体矫正。SDK 按安装角旋转图像，按需居中裁剪、等比缩放。
- **Rectify（矫正流）**：SDK 根据标定参数生成映射表，由 GDC 硬件完成去畸变和立体矫正。

两路共用相机帧率，输出尺寸和拼接方式可以分别设置。启用任一路都需要有效的 EEPROM 标定，可从模组读取，也可指定原始 `.bin` 镜像。

### 1.2 支持的型号与平台

| 型号 | 说明 | RDK X5 | RDK S100 | RDK S600 |
| --- | --- | --- | --- | --- |
| GS130W | 双目 SC132GS，无 IMU，横版 1280×1088，80 mm 基线 | 支持 | 支持 | 支持 |
| GS130WI | 双目 SC132GS，IMU 型号 ICM-42688-P，竖版 1088×1280，70 mm 基线 | 支持 | 支持 | 支持 |
| A1 | 无 IMU 的 A1P | 支持 | 支持 | 支持 |
| A1P | 双目 SC132GS，IMU 型号 ICM-42607-C，竖版 1088×1280，70 mm 基线 | 支持 | 支持 | 支持 |

表中尺寸为安装方向下的默认单目宽 × 高。A1 与 A1P 的默认尺寸相同。各平台的配置见[相机预设](include/dstereo_cam_define.h)。

## 2 构建与安装

### 2.1 构建

在目标 RDK 开发板上构建。请确认系统已提供以下依赖：

- Horizon 多媒体头文件和库：`libvpf`、`libhbmem`、`libcam`（库目录为 `/usr/hobot/lib`）。
- OpenCV 4 开发文件、zlib 静态库和 TBB 动态库。S100、S600 还需要 cJSON 头文件。
- `gcc`、`g++`、GNU Make，打包时还需要 `dpkg-deb`。

从仓库根目录执行以下命令。示例使用 S100。若使用 X5 或 S600，请将 `platform` 分别设为 `RDKX5` 或 `RDKS600`。直接执行 `make` 默认构建 X5，不会自动识别开发板。

```bash
cd core
platform=RDKS100
make "$platform"
"./out/$platform/dsc" version
```

检查提示中的平台和版本，按回车确认。脚本可设置 `DSC_NO_CONFIRM=1` 跳过确认。最后一条命令显示本次构建的库版本和平台，不需要先安装。

- `build/<platform>/`：目标文件和依赖文件。
- `out/<platform>/`：库、`dsc`、示例程序和诊断工具。
- `out/dstereo-cam_<version>+<platform>_<arch>.deb`：Debian 包。版本号来自仓库根目录的 [VERSION](../VERSION)。

只编译库时用 `make PLATFORM=RDKS100 lib`。`make RDKS100` 是完整构建目标，即使后面再加 `lib`，也会构建工具并打包。

### 2.2 安装

完整构建后，在同一终端的 `core/` 目录中安装对应平台的包：

```bash
version=$(cat ../VERSION)
arch=$(dpkg --print-architecture)
sudo dpkg -i "out/dstereo-cam_${version}+${platform}_${arch}.deb"
dpkg -s dstereo-cam
dsc version
```

安装后，`/usr/bin` 下有 `dsc` 及其辅助程序，`/usr/include` 下有 `dstereo_cam.h` 和 `dstereo_cam_define.h`，`/usr/lib/<multiarch>` 下有 `libdstereocam.a` 和 `libdstereocam.so*`。

使用 Python 或 ROS 2 封装前，先安装匹配的 core。升级时请同时更新头文件和库，并重新编译使用 C 预设的程序。

## 3 工具

### 3.1 命令用法

安装后直接运行 `dsc`。如果只想试用刚构建的版本，在 `core/` 下把 `dsc` 换成 `./out/RDKS100/dsc`（以 S100 为例）。用 `dsc help` 查看命令列表，或用 `dsc shell --help` 查看出流参数。

**检查设备**

确认没有其他程序占用相机或 IMU 后再探测。以 S100 为例：

```bash
dsc version
dsc detect camera -b 1 2
dsc detect eeprom -b 1 2
dsc detect imu -b 1 2
```

`-b` 指定 I2C 总线号。预设使用的总线为 X5 `4 6`、S100 `1 2`、S600 `4 5`。省略 `-b` 时扫描 `1 2 4 5 6`。

- `camera` 在 `0x30` 至 `0x33` 查找 SC132GS。双目模组应能识别到两颗传感器，芯片 ID 均为 `0x0132`。
- `eeprom` 在 `0x50` 识别标定格式。识别出格式不代表标定数据已完整读取。
- `imu` 扫描 `0x68` 和 `0x69`。不带 IMU 的型号可以跳过这一步。

`dsc detect` 返回 `0` 只表示扫描完成。请查看输出中的 `found` 数量和各总线的结果。

### 3.2 交互式调试（dsc shell）

下面三条命令任选一条。将 `A1P` 换成实际的[相机型号](#12-支持的型号与平台)。

```bash
# 只开原生流
dsc shell -d A1P -n 1088x1280

# 只开矫正流
dsc shell -d A1P -r 640x480

# 同时开启两路流，分别指定单目尺寸
dsc shell -d A1P -n 1088x1280 -r 640x480 -f 30 -o 200
```

| 选项 | 含义 |
| --- | --- |
| `-d, --device <model>` | 必填：`GS130W`、`GS130WI`、`A1` 或 `A1P` |
| `-n, --native <W>x<H>` | 开启原生流，指定单目宽高 |
| `-r, --rectify <W>x<H>` | 开启矫正流，指定单目宽高 |
| `-f, --fps <fps>` | 两路共用的相机帧率，默认 `30` fps |
| `-o, --odr <odr>` | IMU 输出速率，默认 `200` Hz |

`-n` 和 `-r` 至少指定一个。宽高使用正偶数，中间用小写 `x`。X5 使用 VSE 预缩放，S100 和 S600 使用 PYM，剩余的缩放和旋转由 GDC 处理。输出宽高比改变时会裁剪视野。

进入 `dsc-shell>>` 只是选定配置。输入 `run` 才开始连续采集。按 `Ctrl+C` 停止采集，输入 `exit` 退出。要换型号或分辨率，退出后重新执行 `dsc shell`。

```console
dsc-shell>> eeprom-info
dsc-shell>> imu-info
dsc-shell>> run
```

- `eeprom-info` 显示标定厂商、格式版本和畸变模型。要读取具体内外参，使用 `calib-export`。
- `imu-info` 显示 IMU 型号及可选的采样率、量程和带宽。没有检测到 IMU 时显示 `no IMU detected`。
- `run` 显示帧号、左右目时间戳（秒）和最新的 IMU 数据，不保存文件。终端约每 20 ms 刷新一次（50 Hz），这不是相机帧率。
- `help` 列出内部命令，`exit` 或 `quit` 退出。`run`、`rec` 等命令只在 `dsc shell` 内使用，示例源码见 [samples/](samples/)。

要检查某一路的帧率，请单独启用该流。双流同时开启时，`run` 使用同一个统计窗口计算两路帧率。

**导出标定**

```console
dsc-shell>> calib-export ./calib
```

每路启用的流各写一份 `camchain.yaml`。例如上面的双流配置会生成 `calib/native/` 和 `calib/rectify/`。请按图像所属的流和单目分辨率选用标定，不能混用。

- `cam0` 是左目，`cam1` 是右目。`T_cn_cnm1` 将左目坐标转换到右目坐标。
- 只有检测到 IMU 时才输出 `imu.yaml` 和 `T_cam_imu`。`T_cam_imu` 的方向是 IMU 到相机。
- Kalibr 导出只写 4 个畸变系数。要读取针孔模型的全部 8 个系数，请使用 [C API](#47-标定与外参)。

**录制图像和 IMU**

```console
dsc-shell>> rec -c 100:110 -i 0:200 -o ./capture
```

`-c` 选择各启用流的双目帧对，`-i` 选择 IMU 数据包。两者至少指定一个。这里的 `-o` 是必填的输出目录，不是 `dsc shell` 的 IMU 速率。请使用新目录，避免覆盖同名文件。

每次 `rec` 都从 0 开始，按流独立计数。区间包含起点，不包含终点。上例保留每路第 100 至 109 号帧对，以及第 0 至 199 号 IMU 数据包。索引不是时间戳。

**达到指定数量后仍需按 `Ctrl+C` 才会写文件。** 提前停止只保存已采集的部分。录制数据先存在内存中，`-c` 的区间长度不能超过 512 对；两路同时开启时要为两路分别预留内存。

```text
capture/
├── native/     000100_L.nv12, 000100_R.nv12, ...
├── rectify/    000100_L.nv12, 000100_R.nv12, ...
└── imu.csv
```

每个 `.nv12` 文件只含单目像素数据，不含尺寸和时间戳。`imu.csv` 中的 `timestamp_ns` 单位为纳秒；`is_fsync` 为 `1` 表示该采样带有 FSYNC 标记。

## 4 API 参考

### 4.1 头文件与链接

[dstereo_cam.h](include/dstereo_cam.h) 声明 C API。使用预设时，再包含 [dstereo_cam_define.h](include/dstereo_cam_define.h)：

```c
#include "dstereo_cam.h"
#include "dstereo_cam_define.h"
```

预设宏使用 GNU C 的指定范围初始化语法。安装 core 后，将 [4.9 的完整示例](#49-完整示例) 保存为 `example.c`，用 GCC 编译：

```bash
gcc -std=gnu11 example.c -ldstereocam -o example
./example
```

**从 0.2.0-Alpha 迁移**：`DSC_CONFIG` 现在只接收型号、帧率和 IMU 输出速率。原来的 `RAW` 和 `RESIZE` 改用 Native，`RECT` 改用 Rectify。在 `camera_config` 中分别设置两路的尺寸和布局。读取图像或查询相机标定时，传入对应的 `vflow_type`。配置结构和函数签名均有变化，旧程序需要重新编译。

### 4.2 错误码与生命周期

错误码为 `dsc_err_t`：

| 值 | 含义 |
| --- | --- |
| `DSC_OK` | 成功 |
| `DSC_PARAM_ERROR` | 参数或状态非法 |
| `DSC_UNSUPPORTED` | 不支持的配置或操作 |
| `DSC_NOT_FOUND` | 未找到双目传感器或未识别到所需的标定数据 |
| `DSC_HW_ERROR` | 硬件或 I/O 错误 |
| `DSC_TIMEOUT` | 非阻塞读取时队列为空，或等待接口已到截止时间，可稍后重试 |
| `DSC_THREAD_CLOSED` | 采集尚未启动或已停止 |

正常调用顺序：`dsc_create()` → `dsc_init()` → `dsc_start()` → 读取数据 → `dsc_stop()` → `dsc_deinit()` → `dsc_destroy()`。

- `dsc_init()` 探测设备并加载标定，不启动采集。即使只开 Native，也必须有有效标定。未检测到 IMU 不影响相机初始化。
- 初始化成功后可以直接查询标定，不必调用 `dsc_start()`。若要更改出流配置，先调用 `dsc_deinit()`，再用新配置初始化。
- `dsc_deinit()` 会在必要时停止采集，释放设备资源，但保留句柄。最后用 `dsc_destroy()` 释放句柄。不要在后台线程仍运行时销毁句柄。

### 4.3 配置

**先选预设，再改需要的字段。** `DSC_CONFIG(device, fps, odr)` 根据 `dsc_platform()` 返回的编译平台和型号生成 `dsc_config_t`。如果平台与型号的组合不存在，宏会打印错误并调用 `exit(1)`。

与 `dsc shell` 不同，C 预设默认开启两路流，均不拼接。下面的配置让 A1P 输出 1088×1280 的原生左右图，同时把矫正后的两张 640×480 图像上下拼成 640×960：

```c
dsc_config_t cfg = DSC_CONFIG("A1P", 30, 200);
cfg.camera_config.rectify_output_width = 640;
cfg.camera_config.rectify_output_height = 480;
cfg.camera_config.rectify_stereo_layout = DSC_STEREO_LAYOUT_TOP_BOTTOM;
```

只需一路时，将另一路的 `native_vflow_enable` 或 `rectify_vflow_enable` 设为 `false`。两路都关闭会使 `dsc_init()` 返回 `DSC_PARAM_ERROR`。

**相机 `camera_config`**（`dsc_camera_config_t`）

- `native_output_width` / `native_output_height` 和 `rectify_output_width` / `rectify_output_height` 分别指定两路流的单目尺寸。`native_stereo_layout` 和 `rectify_stereo_layout` 分别指定[拼接方式](#45-读取图像)。
- `fps` 是两路共用的帧率，必须为正数。`sensor_width`、`sensor_height` 是传感器输入尺寸，`line_length`、`frame_length` 是时序参数。调整输出分辨率时无需改动它们。
- `bus[]` 的前 `bus_num` 项是候选 I2C 总线号，最多 32 项。`left_addr` 和 `right_addr` 分别是左右目地址。
- `bus_mipi_rx[]` 和 `bus_reset_gpio[]` 以**实际总线号**为下标。例如 `bus[0] = 4` 时查 `bus_mipi_rx[4]`。`0xFF` 表示未配置 MIPI RX，`-1` 表示不控制复位 GPIO。
- `tuning_file` 指定 ISP 调优库。S100 和 S600 的预设使用 `lib_sc132gs_linear.so`，X5 使用 `NULL`，即不加载。
- `fsync_camera` 指定哪一目的 LPWM 触发沿用于 IMU 同步。

**IMU `imu_config`**（`dsc_imu_config_t`）

- `bus[]` 和 `addr` 指定候选总线和 I2C 地址。`bus_num = 0` 禁用 IMU 探测。
- `odr_hz` 必须使用对应 IMU 的输出速率。ICM-42688-P 可选 `200`、`500` Hz；ICM-42607-C 可选 `25`、`50`、`100`、`200`、`400`、`800`、`1600` Hz。
- `accel_fsr_g` 和 `gyro_fsr_dps` 分别设置加速度计和陀螺仪量程。`bw_sel` 是两者共用的滤波器带宽档位，具体取值见 `dsc_get_imu_info()`。

**标定来源 `eeprom_config`**（`dsc_eeprom_config_t`）

- `from_file` 为 `NULL` 或 `""` 时，SDK 按 `bus[]` 顺序探测前 `bus_num` 条总线，地址由 `addr` 指定（通常为 `0x50`）。`bus_num = 0` 会跳过硬件探测。
- 要从文件加载标定，在 `dsc_init()` 前设置 `cfg.eeprom_config.from_file = "/path/to/eeprom.bin";`。文件必须是原始 EEPROM 镜像，文件偏移 N 对应 EEPROM 地址 N。`calib-export` 导出的 YAML 不能作为输入。
- 指定文件后，读取失败不会回退到硬件 EEPROM。镜像只替代标定数据源，仍需连接双目相机。

**队列 `camera_fifo` 和 `imu_fifo`**（`dsc_fifo_config_t`）

- `camera_fifo.depth` 是每个图像队列的容量，最小为 2。`imu_config.bus_num > 0` 时，`imu_fifo.depth` 也必须至少为 2。预设分别缓存 4 对图像和 1024 个 IMU 数据包（带 IMU 的型号）。
- `mode` 决定队列满时的处理方式。预设使用 `DSC_FIFO_DROP_OLD` 丢弃最旧的数据；`DSC_FIFO_DROP_NEW` 则保留队列中的数据，拒绝新数据。

### 4.4 启动与停止数据流

```c
dsc_err_t dsc_start(dsc_device_t *dev);
void      dsc_stop(dsc_device_t *dev);
```

`dsc_start()` 为所有启用的流启动后台采集。返回 `DSC_OK` 不代表已有图像。检测到 IMU 时，相机线程会等待 FSYNC 握手；没有 IMU 时跳过这一步。采集中再次调用 `dsc_start()` 会返回 `DSC_PARAM_ERROR`。

`dsc_stop()` 停止采集并等待线程退出。正常停止后可再次启动。若后台线程报错，请先调用 `dsc_deinit()`，再重新初始化。

### 4.5 读取图像

图像以 NV12 格式返回：

```c
typedef struct dsc_image_nv12_s{
    uint8_t *data;        /* Y 平面后跟交错 UV；用 free() 释放 */
    uint32_t width, height;
    uint64_t timestamp_ns;
    uint64_t sys_timestamp_ns;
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
dsc_err_t dsc_wait_frames(dsc_device_t *dev, uint32_t timeout_ms);
```

`vflow_type` 取 `DSC_VFLOW_TYPE_NATIVE` 或 `DSC_VFLOW_TYPE_RECTIFY`。开启拼接后，SDK 仍保留左右目分离帧。帧对和拼接图分别排队，读取其中一个不会从另一个队列移除数据。

**读取和释放**

- 读取函数不阻塞。采集中，队列为空时返回 `DSC_TIMEOUT`；读取未启用的流或未开启的拼接输出时返回 `DSC_PARAM_ERROR`。只在 `DSC_OK` 时使用输出缓冲区。
- 需要等待而不是轮询时调用 `dsc_wait_frames()`：阻塞到自它上次返回 `DSC_OK` 以来任一已启用的流入队了帧对或拼接图、设备离开运行态、或 `timeout_ms` 超时（返回 `DSC_TIMEOUT`）。下一次读取拿到什么取决于所配 FIFO 策略和读取者落后了多少。每个等待接口只从一个线程调用，可与 `dsc_wait_imu()` 并发。
- `dsc_available_frames()` 返回帧对数，`dsc_available_stereo_frames()` 返回拼接图数。计数是瞬时值，设备未启动或发生故障时也会返回 0。需要区分原因时，检查读取函数的返回值。
- 每张图占 `width × height × 3 / 2` 字节。成功读取后，调用方要分别执行 `free(left.data)` 和 `free(right.data)`，或对拼接图执行 `free(image.data)`。

**拼接布局**

`DSC_STEREO_LAYOUT_NONE` 只输出分离帧。以下布局均以单目 `W × H` 为输入：

| `dsc_stereo_layout_t` | 排列顺序 | 拼接尺寸 |
| --- | --- | --- |
| `DSC_STEREO_LAYOUT_LEFT_RIGHT` | 左图在左，右图在右 | `2W × H` |
| `DSC_STEREO_LAYOUT_RIGHT_LEFT` | 右图在左，左图在右 | `2W × H` |
| `DSC_STEREO_LAYOUT_TOP_BOTTOM` | 左图在上，右图在下 | `W × 2H` |
| `DSC_STEREO_LAYOUT_BOTTOM_TOP` | 右图在上，左图在下 | `W × 2H` |

**图像时间戳**

左右目分别保留各自的 `timestamp_ns`。SDK 用 LPWM 触发沿与帧起始时刻的中点估算曝光中点。若帧起始时间不晚于触发时间，则使用触发时间；触发时间无效时，读帧接口返回 `DSC_HW_ERROR`。拼接图的时间戳取左右目时间戳的中点。

`sys_timestamp_ns` 是与 `timestamp_ns` 同一瞬间的内核 `CLOCK_REALTIME` 读数，来自帧驱动在帧完成时上报的内核时钟对，因此不含到达延迟。`sys_timestamp_ns - timestamp_ns` 把相机钟（图像与 IMU 共用）换算到系统钟。拼接图在两目都带内核时间戳时取两目的中点，否则为 0。平台不上报内核钟、或该帧的时钟对不可用时该字段为 0，此时不要做换算。RDK X5 上 `dsc_start()` 之后每目的第一帧会被丢弃，因为它的内核时间戳与硬件时间戳不一致。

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
dsc_err_t dsc_wait_imu(dsc_device_t *dev, uint32_t timeout_ms);
const char *dsc_get_imu_name(dsc_device_t *dev);
const char *dsc_get_imu_info(dsc_device_t *dev);
```

初始化后用 `dsc_get_imu_name()` 判断是否检测到 IMU。它与 `dsc_get_imu_info()` 返回的字符串均无须释放。未检测到 IMU 时，两者都返回 `NULL`。

`dsc_available_imu()` 返回当前排队的数据包数。采集中调用 `dsc_get_imu_packet()` 不会阻塞。队列为空时返回 `DSC_TIMEOUT`，没有可用 IMU 时返回 `DSC_PARAM_ERROR`。`dsc_wait_imu()` 阻塞到有一批数据包入队、设备离开运行态或 `timeout_ms` 超时；一次唤醒可能对应多个数据包，请循环调用 `dsc_get_imu_packet()` 直到返回 `DSC_TIMEOUT`。

**IMU 时间戳**

- `is_fsync` 表示该采样是否携带 FSYNC 标记。SDK 以 `fsync_camera` 对应的 LPWM 触发沿为同步基准，而不是图像的曝光中点。
- `timestamp_ns` 是相机时钟上的采样时间，单位为纳秒。若加速度计和陀螺仪有相同且已知的滤波群延迟，SDK 会在输出前扣除这段延迟；否则不补偿。应用层不要重复扣除。
- 图像和 IMU 时间戳代表不同的采样时刻。直接相减不能测出传输延迟。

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

**按出图流读取标定。** `dsc_init()` 为每路启用的流分别保存标定。即使两路输出尺寸相同，也不要把 Native 的内参用于 Rectify。

- `DSC_VFLOW_TYPE_NATIVE`：保留镜头的畸变模型和物理相机位姿。SDK 已按实际裁剪和缩放调整焦距、主点及内参矩阵 `K`。
- `DSC_VFLOW_TYPE_RECTIFY`：返回虚拟平行相机的内外参。相机光心位置不变，坐标轴随矫正旋转。模型为 `DSC_DIST_PINHOLE`，畸变系数全为 0，不需要再次去畸变。

矩阵按行主序存储。`fx`、`fy`、`cx`、`cy` 的单位是像素，坐标以各自的单目图像为准。`dsc_calibration_t` 中的每组 `R`、`T` 将传感器坐标转换到公共参考系：`p_reference = R * p_sensor + T`。初始参考系由 EEPROM 驱动选择。

```c
dsc_err_t dsc_get_camera_intrinsics(
    dsc_device_t *dev, dsc_vflow_type_t vflow_type,
    dsc_camera_index_t cam_idx, dsc_camera_intrinsics_t *intrinsics);
dsc_err_t dsc_get_imu_intrinsics(
    dsc_device_t *dev, dsc_imu_intrinsics_t *intrinsics);
dsc_err_t dsc_get_calibration(
    dsc_device_t *dev, dsc_vflow_type_t vflow_type,
    dsc_calibration_t *calibration);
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

- 带 `vflow_type` 的标定接口只能操作已启用的流。对未启用的流调用会返回 `DSC_PARAM_ERROR`。`cam_idx` 取 `DSC_CAMERA_LEFT_IDX` 或 `DSC_CAMERA_RIGHT_IDX`。
- `dsc_get_relative_R()` 和 `dsc_get_relative_T()` 将 `from_frame` 中的点转换到 `to_frame`：`p_to = R * p_from + T`。例如，左目到右目依次传入 `DSC_REF_CAMERA_LEFT`、`DSC_REF_CAMERA_RIGHT`。只有模组具备 IMU 标定时才使用 `DSC_REF_IMU`。
- `dsc_convert_calibration()` 把指定传感器在新参考系下的位姿设为 `(ref_R, ref_T)`，保持传感器之间的相对位姿不变。只影响所选流后续的标定查询，不改变图像、矫正网格或另一路的标定。重新初始化后，此次转换失效。
- `dsc_get_eeprom_name()` 和 `dsc_get_eeprom_info()` 返回静态字符串；未识别出标定格式时返回 `NULL`。
- `camera_install_angle` 是顺时针安装旋转角，单位为度，取 90 的整数倍。

### 4.8 版本与平台信息

```c
const char *dsc_version(void);
const char *dsc_platform(void);
```

两者分别返回当前加载的库版本和编译平台（`RDKX5`、`RDKS100` 或 `RDKS600`）。不要修改或释放返回的字符串。

### 4.9 完整示例

下面的程序使用 [4.3 的双流配置](#43-配置)，从 Native 读取一对左右图，从 Rectify 读取一张上下拼接图。程序最多轮询约 5 秒，分别检查两次读取的结果。两路独立排队，不能仅凭读取顺序判断它们是否来自同一次曝光。

```c
#include "dstereo_cam.h"
#include "dstereo_cam_define.h"
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

int main(void)
{
    const dsc_vflow_type_t native = DSC_VFLOW_TYPE_NATIVE;
    const dsc_vflow_type_t rectify = DSC_VFLOW_TYPE_RECTIFY;
    dsc_config_t cfg = DSC_CONFIG("A1P", 30, 200);
    cfg.camera_config.rectify_output_width = 640;
    cfg.camera_config.rectify_output_height = 480;
    cfg.camera_config.rectify_stereo_layout = DSC_STEREO_LAYOUT_TOP_BOTTOM;

    dsc_device_t *dev = dsc_create();
    if (!dev) return 1;

    dsc_err_t err = dsc_init(dev, &cfg);
    if (err != DSC_OK) goto done;
    err = dsc_start(dev);
    if (err != DSC_OK) goto done;

    for (int i = 0; i < 500; ++i) {
        if (dsc_available_frames(dev, native) &&
            dsc_available_stereo_frames(dev, rectify)) break;
        usleep(10000);
    }

    dsc_image_nv12_t left, right, stitched;
    err = dsc_get_frame_nv12(dev, native, &left, &right);
    if (err != DSC_OK) goto done;
    printf("Native: left %ux%u, right %ux%u\n",
           left.width, left.height, right.width, right.height);
    free(left.data);
    free(right.data);

    err = dsc_get_stereo_frame_nv12(dev, rectify, &stitched);
    if (err != DSC_OK) goto done;
    printf("Rectify: %ux%u, timestamp %llu ns\n", stitched.width,
           stitched.height, (unsigned long long)stitched.timestamp_ns);
    free(stitched.data);

done:
    if (err != DSC_OK) fprintf(stderr, "DSC error: %d\n", (int)err);
    dsc_stop(dev);
    dsc_deinit(dev);
    dsc_destroy(dev);
    return err == DSC_OK ? 0 : 1;
}
```

[编译和运行](#41-头文件与链接)后，Native 应显示左右目各 1088×1280，Rectify 应显示 640×960。连续采集、录制和标定导出的实现见 [samples/](samples/)。
