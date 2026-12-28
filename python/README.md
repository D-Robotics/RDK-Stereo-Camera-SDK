# RDK Stereo Camera SDK — Python Interface

**English** | [简体中文](README.zh-CN.md)

> A `ctypes` binding that returns images as NumPy arrays, IMU samples as `ImuPacket` objects and calibration data as `Calibration` objects.

## Overview

`dstereo_cam` is the Python interface to `libdstereocam`. It mirrors the C ABI with `ctypes` and hands back numpy arrays, so a capture loop is a few lines of plain Python. The binding does no image processing, stereo matching or filtering of its own, and it does not bundle the native library.

| Item | Description |
| --- | --- |
| Python | 3.10 or newer |
| Native library | `libdstereocam.so` (the `dstereo-cam` package) |
| Runtime dependency | `numpy` |
| Typing | ships `py.typed` and `__init__.pyi` |
| Platform | RDK X5, RDK S100, RDK S600 |

## Model Presets

`preset()` mirrors the C presets for the main camera models below.

| Model | IMU | RDK X5 | RDK S100 | RDK S600 |
| --- | --- | --- | --- | --- |
| GS130W | No | Supported | Supported | Supported |
| GS130WI | Yes, ICM-42688-P | Supported | Supported | Supported |
| A1 | No | Supported | Supported | Supported |
| A1P | Yes, ICM-42607-C | Supported | Supported | Supported |

## Requirements

- Python 3.10 or newer, and `numpy` (>= 1.20).
- An installation of `libdstereocam` that matches this binding. The wheel does **not** include the native library; the two must use compatible versions because the binding mirrors the C structures directly. The binding resolves it in this order:

  1. the `DSC_LIB` environment variable,
  2. `ldconfig` (via `ctypes.util.find_library`),
  3. `libdstereocam.so` on the default search path.

  On first load, if the installed Python package version is available, the binding warns when the native library is older than the package and refuses to load it when it is newer. `library_version()` and `library_platform()` report what was actually loaded.

## Install

**1. Install the native library first**

```bash
# Check whether it is already installed
dpkg -s dstereo-cam

# If not installed, run from the repository root after building core (S100 example)
sudo dpkg -i "core/out/dstereo-cam_$(cat VERSION)+RDKS100_$(dpkg --print-architecture).deb"
```

**2. Build and install the binding**

```bash
# Build on the board (needs setuptools and wheel installed)
cd python && bash build-wheel.sh

# Install the wheel just built
python3 -m pip install dist/dstereo_cam-*.whl
```

The script builds with `pip wheel --no-deps --no-build-isolation`, using the `setuptools` and `wheel` already on the board. The version comes from the repository-level `VERSION` file, so build from the checkout. The script removes `build/`, `dist/` and `dstereo_cam.egg-info/` before each build or when you run `bash build-wheel.sh clean`.

## Quick start

```python
import dstereo_cam

config = dstereo_cam.preset("GS130WI", 30, 200)
config["camera_config"].update(
    native_output_width=544, native_output_height=448,
    rectify_output_width=544, rectify_output_height=448,
)

with dstereo_cam.Device(config) as device:
    device.start()

    calibration = device.calibration(dstereo_cam.VflowType.NATIVE)
    device.wait_frames(1000)
    images = device.read_image(dstereo_cam.VflowType.NATIVE)
    if images is None:
        raise RuntimeError("Failed to read the native frame pair")
    print(images["left"].shape, images["left"].timestamp_ns)

    packet = device.read_imu()
    if packet is not None:
        print(packet.accel, packet.gyro, packet.temp)
```

`preset()` fills every field for known hardware; `config()` returns the same dict with everything unset if you would rather set the fields yourself. Either way it is an ordinary nested dict you may edit before handing it to `Device`:

```python
config["camera_config"]["native_stereo_layout"] = dstereo_cam.StereoLayout.TOP_BOTTOM
# read_image(VflowType.NATIVE) then returns {"stitched": Image} instead of {"left": ..., "right": ...}
```

Each flow has its own size and stitch layout: `native_*` and `rectify_*`. `read_image(VflowType.RECTIFY)` returns the rectified frames, and `calibration(VflowType.RECTIFY)` the matching virtual intrinsics and extrinsics.

Use the calibration and left image from the unstitched example above:

```python
print(calibration.camera_left.K, calibration.install_angle)

import cv2
bgr = cv2.cvtColor(images["left"], cv2.COLOR_YUV2BGR_NV12)
```

The model name is not a platform argument: `preset()` reads the platform from the loaded native library, exactly as the C `DSC_CONFIG` macro does. Hardware without a preset raises `ValueError`, where the macro prints to stderr and exits.

## API

`read_image()` and `read_imu()` return `None` for any C read result other than `DSC_OK`. `None` alone cannot distinguish an empty queue from a hardware fault. SDK errors during initialization, startup or calibration queries raise `DSCError`.

### Module

| Name | Description |
| --- | --- |
| `preset(device, fps=30, odr=200)` | Filled configuration for known hardware |
| `config()` | Empty configuration, every field unset |
| `library_version()` / `library_platform()` | Version and platform of the loaded `libdstereocam` |
| `package_version()` / `__version__` | Version recorded when the wheel was built, or `None` |

### Device

| Member | Description |
| --- | --- |
| `Device(config)` | Validate the configuration, initialize the hardware, detect the IMU |
| `start()` / `stop()` | Begin and end capture; `start()` returns `self` |
| `close()` | Stop capture and release every resource; safe to call twice |
| `closed`, `layout(vflow_type)` | Whether the device is released, and the stitch layout of one flow |
| `imu_name`, `imu_info`, `eeprom_name`, `eeprom_info` | Identity strings, or `None` when absent |
| `available_frames(vflow_type)`, `available_stereo_frames(vflow_type)`, `available_imu()` | Queue depths; `0` while capture is not running |
| `read_image(vflow_type)` | `{"stitched": Image}` or `{"left": Image, "right": Image}`, else `None` |
| `read_imu()` | One `ImuPacket`, else `None` |
| `wait_frames(timeout_ms)`, `wait_imu(timeout_ms)` | Block for new data; `True` on arrival, `False` on timeout or when capture is not running |
| `calibration(vflow_type)` | Full stereo and IMU calibration of one flow |
| `camera_intrinsics(camera, vflow_type)`, `imu_intrinsics()` | One eye's intrinsics of one flow, or the IMU's |
| `relative_R(from_frame, to_frame, vflow_type)`, `relative_T(from_frame, to_frame, vflow_type)` | Rotation `(3, 3)` and translation `(3,)` between reference frames |
| `convert_calibration(ref_frame, R, T, vflow_type)` | Change the reference frame for one flow, preserving relative poses |

`relative_R`/`relative_T`/`convert_calibration` take a `ReferenceFrame`; `R` must hold 9 values and `T` three, and a wrong length raises `ValueError` before the C call. `vflow_type` defaults to `VflowType.NATIVE` everywhere it is optional.

### Values

| Type | Description |
| --- | --- |
| `Image` | An `np.ndarray` subclass shaped `(height * 3 // 2, width)`, `uint8`; carries `timestamp_ns`, `sys_timestamp_ns` (kernel `CLOCK_REALTIME` for the same instant, `0` when not reported), `width`, `height` and the zero-copy views `y_plane()` / `uv_plane()` |
| `ImuPacket` | `accel` `(3,)` m/s², `gyro` `(3,)` rad/s, `temp` °C, `is_fsync`, `timestamp_ns` |
| `CameraIntrinsics` | `fx`, `fy`, `cx`, `cy`, `K` `(3, 3)`, `dist_coeffs` `(8,)`, `dist_model` |
| `ImuIntrinsics` | Misalignment, scale, bias, noise and random walk for accelerometer and gyroscope |
| `Calibration` | The two camera intrinsics, the `R` / `T` poses, and `install_angle` |
| `DSCError` | A failed call: `.code`, `.reason`, `.func`; a `RuntimeError` subclass |
| Enums | `ErrorCode`, `VflowType`, `CameraIndex`, `StereoLayout`, `FifoMode`, `DistModel`, `ReferenceFrame` |

## Configuration

The configuration is a plain nested dict with five sections, mirroring `dsc_config_t` field by field. `preset()` fills all of them for known hardware, so building one by hand is only needed for unusual setups.

| Section | Fields |
| --- | --- |
| `camera_config` | `bus`, `left_addr`, `right_addr`, `sensor_width`, `sensor_height`, `fps`, `line_length`, `frame_length`, `tuning_file`, `native_vflow_enable`, `native_output_width`, `native_output_height`, `rectify_vflow_enable`, `rectify_output_width`, `rectify_output_height`, `native_stereo_layout`, `rectify_stereo_layout`, `bus_mipi_rx`, `bus_reset_gpio`, `fsync_camera` |
| `imu_config` | `bus`, `addr`, `odr_hz`, `accel_fsr_g`, `gyro_fsr_dps`, `bw_sel`, `fsync_falling_edge` |
| `eeprom_config` | `bus`, `addr`, `from_file` |
| `camera_fifo` | `depth`, `mode` |
| `imu_fifo` | `depth`, `mode` |

- `bus_mipi_rx` and `bus_reset_gpio` are `{bus: mipi_rx}` and `{bus: gpio}` dicts, respectively. `bus_num` is not a field in the dict; it is `len(bus)`.
- `imu_config.fsync_falling_edge` starts at `False` (every preset latches FSYNC on the rising edge of the trigger pulse). `True` latches on the falling edge; the SDK adds the trigger pulse width back, so IMU timestamps stay on the rising edge the camera stamps use.
- `tuning_file` and `from_file` are `str` paths or `None`; `None` means load no tuning file / read the hardware EEPROM, which is meaningful to the SDK rather than "unset". `from_file` must name a raw `.bin` EEPROM image.
- Every other `None` is rejected when the `Device` is constructed, so nothing silently stays at zero.

## Features

- **numpy-native frames**: a frame is an `np.ndarray` shaped `(height * 3 // 2, width)`, and `y_plane()` / `uv_plane()` are zero-copy views, so no pixel data is copied on the way out of the SDK.
- **Explicit buffer ownership**: the SDK allocates the frame with `malloc` and hands ownership over; the `Image` frees it once the last reference is gone, so a frame stays valid as long as any view or slice of it is alive.
- **Timestamps that survive slicing**: `timestamp_ns` and `sys_timestamp_ns` are carried by `Image` and its views. An operation returning a plain `numpy.ndarray` (`cv2.cvtColor`, for instance) drops them, so read the timestamps first.
- **Non-blocking reads**: if no data is available, `read_image()` and `read_imu()` return `None` without waiting for the next frame or sample. To block instead, call `wait_frames()` or `wait_imu()` first.
- **Enum values**: `_abi.py` mirrors the values in `dstereo_cam.h`. Importing the enums does not load the native library.
- **Safe lifetime**: `Device` is a context manager and also warns with a `ResourceWarning` if it is left unclosed; a failure while closing never masks the exception already propagating.
- **Typed**: the package ships `py.typed` and `__init__.pyi`, so editors and type checkers see the full API.

Not implemented: image processing, stereo matching, IMU filtering, recording, or device discovery beyond what `libdstereocam` itself reports.

## Hardware test

`test/test_dstereo_cam.py` is a hardware test rather than a unit test: it walks the public API, measures the queues, and writes the captured frames as PNG.

```bash
cd python
python3 -m pip install '.[test]'                     # the test needs OpenCV
python3 test/test_dstereo_cam.py GS130WI 30 200
python3 test/test_dstereo_cam.py GS130WI 30 200 --native 544x448 --rectify 544x448 --stitch top_bottom --output-dir dsc_images_stitched
```

The positional arguments are `device`, `fps` and `odr`. `--native`, `--rectify` and `--stitch` change the preset defaults; both flows are exercised. The test can run from the checkout without installing the Python package, but requires the native library and a stereo camera. It skips IMU capture if no IMU is detected. Frames go to `dsc_images/` by default; use `--output-dir` to choose another directory. `--overwrite` first deletes existing `*.png` files in the target directory.
