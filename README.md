# RDK Stereo Camera SDK

**English** | [简体中文](README.zh-CN.md)

The RDK Stereo Camera SDK supports the RDK stereo camera and its onboard IMU on RDK boards. It consists of a native C library plus Python and ROS 2 wrappers built on it.

> **Developer preview (Alpha).** This release is intended for evaluation. Interfaces, configuration presets and behaviour may change without notice. Feedback and contributions are welcome through the [D-Robotics developer community](https://forum.d-robotics.cc/).

## Overview

The hardware pipeline is implemented once, in the native library: sensor capture and ISP processing, rectification on the GDC hardware, calibration read from the onboard EEPROM, and IMU sampling aligned to the camera time base through FSYNC.

| Layer | Directory | Contents |
| --- | --- | --- |
| Core | `core/` | `libdstereocam`, the public C headers, the `dsc` tools, and Debian packaging |
| Python wrapper | `python/` | The `dstereo_cam` package, which binds `libdstereocam` through `ctypes` |
| ROS 2 wrapper | `ros2/` | The `dstereo_cam` package, which publishes camera, IMU and TF data |

Both wrappers require a compatible build of `libdstereocam`.

## Requirements

- **Hardware**: an RDK development board and a stereo camera. Some models include an IMU.
- **Core**: the Horizon multimedia libraries, OpenCV 4 and TBB (all shipped with RDK OS).
- **Python wrapper**: Python 3.10 or later and `numpy`. Building the wheel additionally requires `setuptools` and `wheel`.
- **ROS 2 wrapper**: ROS 2 Humble or Jazzy. Web preview requires the TROS packages `hobot_codec` and `websocket`; stereo depth also requires `hobot_stereonet`.

The current release implements the RDK X5, RDK S100 and RDK S600 backends.

## Repository layout

```text
core/
  include/dstereo_cam.h        Public C API
  include/dstereo_cam_define.h Platform configuration presets
  src/                         Library implementation (base, devices, tools)
  samples/                     dsc front end and sample programs
python/
  dstereo_cam/                 Python wrapper, with type stubs
  test/test_dstereo_cam.py     Hardware test
ros2/src/dstereo_cam/          ROS 2 package: node, launch files, documentation
VERSION                        Version shared by Core and the Python wrapper
LICENSE
```

## Build and installation

### 1. Core

The library, the tools and the Debian package are built with the GNU Makefile in `core/`.

```bash
make -C core RDKX5
```

Build output is written to `core/build/<platform>/` and `core/out/<platform>/`, and the Debian package to `core/out/`.

```bash
# Check whether the SDK is already installed
dpkg -s dstereo-cam

# If not, install the Debian package built from core/
sudo dpkg -i "core/out/dstereo-cam_$(cat VERSION)+RDKX5_$(dpkg --print-architecture).deb"
```

See the [Core README](core/README.md) for details.

### 2. Python wrapper

The wheel is built on the board with the toolchain already present.

```bash
bash python/build-wheel.sh
python3 -m pip install python/dist/dstereo_cam-*.whl
```

The wheel does not bundle the native library; it loads `libdstereocam` at run time.

See the [Python README](python/README.md) for details.

### 3. ROS 2 wrapper

```bash
cd ros2
source /opt/ros/humble/setup.bash     # or: source /opt/ros/jazzy/setup.bash
if [ -f "/opt/tros/$ROS_DISTRO/setup.bash" ]; then source "/opt/tros/$ROS_DISTRO/setup.bash"; fi
colcon build --packages-select dstereo_cam
source install/setup.bash
```

See the [ROS 2 README](ros2/src/dstereo_cam/README.md) for details.

On RDK S600, the packaged `tros-jazzy-hobot-stereonet` (2.4.6) does not include the S600 tensor-stride fix or the S600 models. Build `hobot_stereonet` from source with `-DPLATFORM_S600=ON` and source that workspace before launching StereoNet; the commands are in the [ROS 2 README](ros2/src/dstereo_cam/README.md).

## Getting started

**Command-line tools**

The `dsc` tools are installed together with Core, and the sample sources are kept in [core/samples/](core/samples). They serve both as diagnostic utilities and as reference implementations.

```bash
dsc help                                     # list the available commands
dsc version                                  # SDK version and build platform
dsc detect eeprom -b 4 6                     # scan I2C buses and addresses
dsc shell -d GS130WI -n 1088x1280            # interactive debugging
```

**C**

```c
#include "dstereo_cam.h"
#include "dstereo_cam_define.h"

int main(void)
{
    dsc_config_t config = DSC_CONFIG("GS130WI", 30, 200);
    dsc_device_t *device = dsc_create();
    if (!device) return 1;
    dsc_err_t err = dsc_init(device, &config);
    if (err == DSC_OK) err = dsc_start(device);
    dsc_stop(device);
    dsc_deinit(device);
    dsc_destroy(device);
    return err == DSC_OK ? 0 : 1;
}
```

Complete programs are provided in [core/samples/](core/samples).

**Python**

```python
import dstereo_cam

config = dstereo_cam.preset("GS130WI", 30, 200)
with dstereo_cam.Device(config) as device:
    device.start()
    while (images := device.read_image()) is None:
        pass
    left = images["left"]
```

**ROS 2**

The ROS 2 package publishes the camera, the calibration data and the IMU as standard messages.

```bash
ros2 launch dstereo_cam dstereo_cam.launch.py device:=GS130WI             # images, calibration, IMU and TF
ros2 launch dstereo_cam dstereo_cam_websocket.launch.py device:=GS130WI   # the same, previewed in a browser
ros2 launch dstereo_cam dstereo_cam_stereonet.launch.py device:=GS130WI   # stereo depth on the same page
```

See the [ROS 2 README](ros2/src/dstereo_cam/README.md) for the topic and parameter reference.

## Features

- **Hardware rectification.** The GDC hardware undistorts and rectifies the `rectify` stream without host-side image processing.
- **Selectable stereo layouts.** The two eyes may be delivered separately or combined into a single frame.
- **Calibration from the EEPROM.** Intrinsics, distortion coefficients, extrinsics and IMU parameters are read from the onboard EEPROM or its raw image.
- **FSYNC-aligned IMU.** The camera drives the IMU time base, so both streams are expressed on a single clock.
- **Standard ROS 2 interfaces.** Images, camera information, inertial data and static transforms are published as standard messages; no custom message types are introduced.
- **Consistent versioning.** The native library and the Python wrapper share the version declared in `VERSION`.
