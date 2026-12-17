# RDK Stereo Camera SDK Core Interface Reference

**English** | [简体中文](README.zh-CN.md)

## 1 Overview

### 1.1 Introduction

`core` is the core of the RDK Stereo Camera SDK. It is written in C/C++, exposes the C API, and implements all of the SDK's functionality. Both the Python package and the ROS 2 wrapper depend on it.

The SDK captures two camera streams and an IMU:

- **NATIVE**: the original camera image (with the installation rotation applied when the camera is mounted rotated).
- **RECTIFY**: the stereo-rectified image; undistortion and stereo rectification are done by the GDC hardware from the EEPROM calibration.

Both streams have independent output sizes and stereo layouts (separate eyes or one of 4 stitched layouts). The IMU is synchronized to the camera through FSYNC.

### 1.2 Supported Models and Platforms

| Model | Description | RDK X5 | RDK S100 | RDK S600 |
| --- | --- | --- | --- | --- |
| GS130W | Dual SC132GS, no IMU, landscape 1280×1088, 80 mm baseline | Supported | Supported | Supported |
| GS130WI | Dual SC132GS, IMU model ICM42688-P, portrait 1088×1280, 70 mm baseline | Supported | Supported | Supported |
| A1 | A1P without the IMU | Supported | Supported | Supported |
| A1P | Dual SC132GS, IMU model ICM-42607-C, portrait 1088×1280, 70 mm baseline | Supported | Supported | Supported |

All listed camera models are supported on all three platforms. The presets for each model and platform are defined in `dstereo_cam_define.h`.

## 2 Build and Installation

### 2.1 Build

Building is only supported on the platform hardware declared in [1.2 Supported Models and Platforms](#12-supported-models-and-platforms). The following dependencies are required:

- Horizon multimedia libraries (shipped with RDK OS): `libvpf`, `libhbmem`, `libcam` (under `/usr/hobot/lib`)
- OpenCV 4 (shipped with RDK OS)
- TBB
- cJSON (S100 and S600 platform include; shipped with RDK OS)
- The GNU C/C++ toolchain and `make`

Run `make <platform>` in the `core` directory:

```bash
make RDKX5
```

Before compiling, the platform and version of this build are printed for confirmation. Set `DSC_NO_CONFIRM=1` to skip the prompt in scripts:

```console
  ──────────────────────────────────────────────────────────────
    RDK Stereo Camera SDK Core
      platform   RDKX5
      version    0.2.0
  ──────────────────────────────────────────────────────────────

    Check that the build platform matches the platform you will run on.

    Build? [Y/n]
```

Supported platform names: `RDKX5`, `RDKS100`, `RDKS600`. `RDKX5` is used when no platform name is given.

Build output:

```text
build/
└── <platform>/                                # object files and dependency files
out/
├── <platform>/                                # library, sample programs, diagnostic tools
└── dstereo-cam_<version>+<platform>_<arch>.deb    # Debian package
```

### 2.2 Installation

```bash
sudo dpkg -i out/dstereo-cam_<version>+<platform>_<arch>.deb
```

Installed contents:

- `/usr/include`: `dstereo_cam.h`, `dstereo_cam_define.h`
- `/usr/lib/<multiarch>`: `libdstereocam.a`, `libdstereocam.so*`
- `/usr/bin`: `dsc` and its helper tools

Verify the installation:

```bash
dpkg -s dstereo-cam
```

The Python package and the ROS 2 wrapper depend on the library and headers installed here, so install core first.

## 3 Tools

### 3.1 Command Usage

`dsc` is the SDK's command-line entry point. The usage is `dsc <command> [args]`.

| Command | Description |
| --- | --- |
| `dsc help` | Show help |
| `dsc version` | Print the SDK version and build platform |
| `dsc detect <target> [-b <bus...>]` | Scan I2C buses and addresses |
| `dsc shell` | Lock a device configuration and enter interactive debugging, see 3.2 |

**Device configuration** (used by `dsc shell`)

| Option | Meaning |
| --- | --- |
| `-d, --device <model>` | Device model, required: `GS130W`, `GS130WI`, `A1` or `A1P` |
| `-n, --native <W>x<H>` | Enable the native stream at this size |
| `-r, --rectify <W>x<H>` | Enable the rectify stream at this size |
| `-f, --fps <fps>` | Camera frame rate, default `30` |
| `-o, --odr <odr>` | IMU output data rate in Hz, default `200` |

At least one of `--native` and `--rectify` is required.

**dsc version**

```bash
dsc version
```

Prints the SDK version and the build platform.

**dsc detect**

```bash
dsc detect <imu|eeprom|camera> [-b <bus...>]
```

- `<target>`: one of `imu`, `eeprom`, `camera`
- `-b`: I2C buses to scan; defaults to `1 2 4 5 6`
- Addresses are fixed per target: imu `0x68`, eeprom `0x50`, camera `0x30 0x31 0x32 0x33`

Examples:

```bash
dsc detect camera
dsc detect eeprom -b 4 6
dsc detect imu -b 1 2
```

Every command supports `--help`, for example `dsc detect --help`.

### 3.2 Interactive Debugging (dsc shell)

`dsc shell` first locks a device configuration, then enters an interactive sub-shell where every command reuses that configuration:

```bash
dsc shell -d GS130WI -r 1088x1280
dsc shell -d GS130WI -n 1088x1280 -r 952x1120 -f 30 -o 200
```

The options are the device configuration options listed in 3.1. Everything except `-d` and at least one stream option may be omitted.

See [1.2](#12-supported-models-and-platforms) for the camera models. Output sizes are subject to the SDK limits: PYM supports power-of-two reductions down to 1/16, the GDC handles the remaining resize and rotation, and width and height must be even.

What it looks like once entered:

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

Each command under the shell has its source in `samples/`. These programs are both called by `dsc shell` and can be run standalone as C sample programs.

**imu-info**

Prints the detected IMU model and its parameters.

**eeprom-info**

Prints the calibration model in the EEPROM and its contents.

**calib-export &lt;dir&gt;**

Exports the calibration as Kalibr `camchain.yaml` and `imu.yaml` into `<dir>/<stream>/` for every stream enabled in the shell. These files describe each stream's output images, not the original physical calibration.

**run**

Streams every enabled stream and prints the newest camera frame and IMU packet at 50 Hz until Ctrl-C.

**rec**

Records data by index range and writes it out after Ctrl-C.

```console
rec [-c <from:to>] [-i <from:to>] -o <dir>
```

- `-c`: record the camera frames whose index is in `[from, to)`
- `-i`: record the IMU packets whose index is in `[from, to)`
- `-o`: output directory, created when missing

Indices are 0-based and count what the stream produced since it started, so every run numbers its own data from 0. A range is buffered in memory and written when the run ends, so the disk cannot make the capture drop data; the camera range is capped to what fits in RAM.

Records every stream enabled in `dsc shell`, so the output follows the same split:

```text
<dir>/<stream>/000100_L.nv12, 000100_R.nv12
<dir>/imu.csv                                 index,timestamp_ns,acc_xyz,gyro_xyz,temp,is_fsync
```

The number in a file name is the frame's index in the range, so `-c 100:110` writes `000100` through `000109`. `timestamp_ns` is the sample time in nanoseconds on the camera clock, and `is_fsync` is 1 when the packet carries an IMU FSYNC anchor.

**help / exit**

Show the command list and leave the shell.

## 4 API Reference

### 4.1 Header Files and Linking

Include both headers and link against `libdstereocam`:

```c
#include "dstereo_cam.h"
#include "dstereo_cam_define.h"
```

```bash
gcc example.c -ldstereocam -o example
```

`dstereo_cam.h` declares the API; `dstereo_cam_define.h` provides the camera presets and the `DSC_CONFIG` macro. The installed headers are under `/usr/include`, and the library is in the default linker path.

### 4.2 Error Codes and Lifecycle

Errors are returned as `dsc_err_t`:

| Value | Meaning |
| --- | --- |
| `DSC_OK` | Success |
| `DSC_PARAM_ERROR` | Invalid argument or state |
| `DSC_UNSUPPORTED` | Unsupported stream, layout or operation |
| `DSC_NOT_FOUND` | Device, EEPROM, IMU or calibration not found |
| `DSC_HW_ERROR` | Hardware or I/O error |
| `DSC_TIMEOUT` | Operation timed out |
| `DSC_THREAD_CLOSED` | Background capture thread stopped |

The normal lifecycle is `create -> init -> start -> stop -> deinit -> destroy`:

```c
dsc_device_t *dev = dsc_create();
dsc_err_t err = dsc_init(dev, &config);
if (err == DSC_OK) {
    err = dsc_start(dev);
    /* read frames and IMU here */
    dsc_stop(dev);
    dsc_deinit(dev);
}
dsc_destroy(dev);
```

- `dsc_init()` requires calibration from the hardware EEPROM or the supplied EEPROM image. It configures the camera and any detected IMU without starting capture; IMU probing is optional.
- `dsc_start()` starts capture. When an IMU was detected, it first waits for the IMU FSYNC handshake; without an IMU it starts immediately. A repeated call returns `DSC_PARAM_ERROR`.
- `dsc_stop()` stops capture and waits for the background threads to exit. It is a no-op when not running, and `dsc_start()` may be called again afterwards.
- `dsc_deinit()` releases all device resources and calls `dsc_stop()` first if needed. The handle remains valid and can be initialized again.
- `dsc_destroy()` releases the handle. Call `dsc_stop()` or `dsc_deinit()` first; destroying a running handle is undefined behavior.

### 4.3 Configuration

`dsc_config_t` has five parts:

| Field | Contents |
| --- | --- |
| `camera_config` | Camera buses and addresses, sensor size and timing, tuning file, frame rate, both stream settings and layouts, FSYNC camera |
| `imu_config` | IMU buses and address, ODR, accel/gyro full-scale ranges, filter bandwidth |
| `eeprom_config` | EEPROM buses and address, optional raw `.bin` image file |
| `camera_fifo` | Camera frame queue depth and full-queue policy |
| `imu_fifo` | IMU packet queue depth and full-queue policy |

**Camera configuration** (`dsc_camera_config_t`)

- `bus[]` / `bus_num`: the I2C buses to try for the camera; the first `bus_num` entries are used (maximum 32).
- `left_addr`, `right_addr`: I2C addresses of the two cameras.
- `bus_mipi_rx[]`, `bus_reset_gpio[]`: maps indexed like `bus[]`; `0xFF` / `-1` means unconfigured.
- `sensor_width`, `sensor_height`, `line_length`, `frame_length`: sensor timing.
- `tuning_file`: ISP effect library name or path. `NULL` means "do not load" (mapped to `disable` by the camera backend); the platform presets select the library for S100/S600 and `NULL` for X5.
- `fps`: output frame rate.
- `native_vflow_enable`, `native_output_width`, `native_output_height`, `native_stereo_layout`: native stream settings.
- `rectify_vflow_enable`, `rectify_output_width`, `rectify_output_height`, `rectify_stereo_layout`: rectify stream settings.
- `fsync_camera`: which eye's LPWM carries the IMU FSYNC signal.

**IMU configuration** (`dsc_imu_config_t`)

- `bus[]` / `bus_num`: the I2C buses to try; `bus_num = 0` disables IMU probing.
- `addr`: IMU I2C address.
- `odr_hz`: output data rate in Hz (for example 200 or 500).
- `accel_fsr_g`, `gyro_fsr_dps`: accelerometer and gyroscope full-scale ranges.
- `bw_sel`: shared UI-filter bandwidth selector; see `dsc_get_imu_info()`.

**EEPROM configuration** (`dsc_eeprom_config_t`)

- `bus[]` / `bus_num`: the I2C buses to try; `bus_num = 0` disables probing.
- `addr`: EEPROM I2C address (normally `0x50`).
- `from_file`: optional raw `.bin` EEPROM image; a byte at file offset N is the EEPROM byte at address N. `NULL` or `""` reads the I2C EEPROM.

**FIFO configuration** (`dsc_fifo_config_t`)

- `depth`: number of items kept.
- `mode`: `DSC_FIFO_DROP_OLD` discards the oldest item when full; `DSC_FIFO_DROP_NEW` rejects the new item.

**Presets**

`DSC_CONFIG(device, fps, odr)` expands the preset for the platform the library was built for (`dsc_platform()`) and the given device model. A preset fills all fields; modify the returned `dsc_config_t` to change sizes, layouts or any other setting:

```c
dsc_config_t cfg = DSC_CONFIG("A1P", 30, 200);
cfg.camera_config.native_output_width = 544;
cfg.camera_config.native_output_height = 448;
cfg.camera_config.rectify_output_width = 544;
cfg.camera_config.rectify_output_height = 448;
cfg.camera_config.rectify_stereo_layout = DSC_STEREO_LAYOUT_NONE;
```

### 4.4 Starting and Stopping the Streams

```c
dsc_err_t dsc_start(dsc_device_t *dev);
void      dsc_stop(dsc_device_t *dev);
```

`dsc_start()` starts both enabled streams and IMU capture. `dsc_stop()` stops them and joins the background threads. Both streams and the IMU are started and stopped together.

### 4.5 Reading Images

Frames are delivered as NV12 images:

```c
typedef struct dsc_image_nv12_s{
    uint8_t *data;        /* Y plane followed by interleaved UV; release with free() */
    uint32_t width, height;
    uint64_t timestamp_ns;
}dsc_image_nv12_t;
```

Choose the getter that matches the stream's stereo layout:

| Function | Layout | Result |
| --- | --- | --- |
| `dsc_get_frame_nv12(dev, vflow_type, &left, &right)` | any | Separate left and right images |
| `dsc_get_stereo_frame_nv12(dev, vflow_type, &image)` | not `DSC_STEREO_LAYOUT_NONE` | One stitched image |

```c
size_t dsc_available_frames(dsc_device_t *dev, dsc_vflow_type_t vflow_type);
size_t dsc_available_stereo_frames(dsc_device_t *dev, dsc_vflow_type_t vflow_type);

dsc_err_t dsc_get_frame_nv12(
    dsc_device_t *dev, dsc_vflow_type_t vflow_type,
    dsc_image_nv12_t *image_left, dsc_image_nv12_t *image_right);
dsc_err_t dsc_get_stereo_frame_nv12(
    dsc_device_t *dev, dsc_vflow_type_t vflow_type, dsc_image_nv12_t *image);
```

- `vflow_type` is `DSC_VFLOW_TYPE_NATIVE` or `DSC_VFLOW_TYPE_RECTIFY`.
- Both getters are non-blocking. Query the matching `dsc_available_*` function first; a zero count means no frame is currently queued. When the queue is empty, the getter returns `DSC_TIMEOUT`; a disabled stream returns `DSC_PARAM_ERROR`.
- On success, every returned `data` pointer is owned by the caller and must be released with `free()`.
- `timestamp_ns` is the capture timestamp on the camera clock.
- `dsc_get_stereo_frame_nv12()` requires a stitch layout other than `DSC_STEREO_LAYOUT_NONE`; otherwise it returns `DSC_PARAM_ERROR`.
- Layouts: `NONE`, `LEFT_RIGHT`, `RIGHT_LEFT`, `TOP_BOTTOM`, `BOTTOM_TOP`. Horizontal layouts double the width and keep the height; vertical layouts double the height and keep the width.

### 4.6 Reading IMU Data

```c
typedef struct dsc_imu_packet_s{
    float accel[3];       /* m/s^2 */
    float gyro[3];        /* rad/s */
    float temp;           /* degrees Celsius */
    bool  is_fsync;       /* true when this sample carries an IMU FSYNC anchor */
    uint64_t timestamp_ns;
}dsc_imu_packet_t;
```

```c
size_t    dsc_available_imu(dsc_device_t *dev);
dsc_err_t dsc_get_imu_packet(dsc_device_t *dev, dsc_imu_packet_t *out);
const char *dsc_get_imu_name(dsc_device_t *dev);
const char *dsc_get_imu_info(dsc_device_t *dev);
```

- `dsc_available_imu()` returns the current queue depth; 0 means no IMU is present or no data is queued.
- `dsc_get_imu_packet()` is non-blocking; it returns `DSC_TIMEOUT` when the queue is empty and `DSC_PARAM_ERROR` when no IMU is available.
- `timestamp_ns` is on the camera clock and has the known IMU filter delay removed.
- `dsc_get_imu_name()` and `dsc_get_imu_info()` return static strings, or `NULL` when no IMU was detected.

### 4.7 Calibration and Extrinsics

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

All matrices are row-major. Extrinsics map sensor coordinates into the reference frame: `p_reference = R * p_sensor + T`. The EEPROM format determines the initial reference frame.

- `dsc_get_physical_calibration()` copies the original stereo and IMU calibration loaded at initialization from the hardware EEPROM or the raw image in `eeprom_config.from_file`. It is independent of stream selection and unaffected by `dsc_convert_calibration()`.
- For output images, use `dsc_get_calibration()` with the matching stream. `NATIVE` intrinsics reflect the output crop and size. `RECTIFY` reports a virtual parallel stereo pair in the same reference frame. Querying a disabled stream returns `DSC_PARAM_ERROR`.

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

- Calibration queries are valid after `dsc_init()`, whether capture is running or idle.
- `cam_idx` is `DSC_CAMERA_LEFT_IDX` or `DSC_CAMERA_RIGHT_IDX`.
- `dsc_get_relative_R()` / `dsc_get_relative_T()` return `p_to = R * p_from + T`; frames are `DSC_REF_CAMERA_RIGHT`, `DSC_REF_CAMERA_LEFT` and `DSC_REF_IMU`.
- `dsc_convert_calibration()` sets one device pose to `(ref_R, ref_T)` and applies the same rigid transform to the other poses of that stream, preserving relative poses. It affects later calibration and extrinsic queries for that stream only; the other stream, output images and rectification maps are unchanged. Reinitialization discards the conversion.
- `dsc_get_eeprom_name()` / `dsc_get_eeprom_info()` return static strings, or `NULL` when no supported EEPROM was detected.
- `camera_install_angle` is the installation rotation in degrees (multiple of 90).

### 4.8 Version and Platform Information

```c
const char *dsc_version(void);   /* e.g. "0.2.0"; static, do not free */
const char *dsc_platform(void);  /* e.g. "RDKX5", "RDKS100", "RDKS600" */
```

### 4.9 Complete Example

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

More complete programs are provided in [samples/](samples/), including the `dsc` front end, frame recording and calibration export.
