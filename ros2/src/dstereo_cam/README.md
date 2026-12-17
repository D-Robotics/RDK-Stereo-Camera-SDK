# RDK Stereo Camera SDK — ROS 2 Interface

**English** | [简体中文](README.zh-CN.md)

> A lightweight ROS 2 driver that brings the RDK stereo camera and its onboard IMU onto ROS 2 topics by calling the SDK C API directly.

## Overview

`dstereo_cam` publishes the RDK stereo camera and its IMU as **standard ROS 2 messages**. The node calls the SDK C API directly (linking `libdstereocam.so`) and performs no image processing, stereo matching or filtering of its own; in `rect` mode the undistortion and rectification are done by the SDK on the GDC hardware.

| Item | Description |
| --- | --- |
| Language | C++17 (node) + C99 (SDK preset bridge) |
| Build | `ament_cmake` / `colcon` |
| Platform | RDK X5, RDK S100, RDK S600 |
| Requires | ROS 2 Humble or Jazzy, `libdstereocam.so` |

## Model Presets

The node expands the C preset selected by `device`; there is no separate ROS preset table.
The main camera models are listed below.

| Model | IMU | RDK X5 | RDK S100 | RDK S600 |
| --- | --- | --- | --- | --- |
| GS130W | No | Supported | Supported | Supported |
| GS130WI | Yes | Supported | Supported | Supported |
| A1 | No | Supported | Supported | Supported |
| A1P | Yes, ICM-42607-C | Supported | Supported | Supported |

All listed camera models are supported on all three platforms.

## Dependencies

- **Hardware**: an RDK series development board with a stereo camera (some models include an IMU). Currently supported: **RDK X5**, **RDK S100** and **RDK S600**.
- **ROS 2**: Humble or Jazzy. Source the distribution installed on the board, and on a TROS system source the TROS overlay after it:

  ```bash
  source /opt/ros/humble/setup.bash     # or: source /opt/ros/jazzy/setup.bash
  source /opt/tros/humble/setup.bash    # only on TROS, matching the distro above
  ```

- **SDK**: the `dstereo-cam` package, which provides `libdstereocam.so`, `libdstereocam.a`, `dstereo_cam.h` and `dstereo_cam_define.h`. It has to be installed separately.
- **Optional**: the TROS packages `hobot_codec` and `websocket` (web preview), and `hobot_stereonet` (stereo depth).

## Build

**1. Install the SDK first**

```bash
# Check whether it is already installed
dpkg -s dstereo-cam

# If not, install the deb built from core/ (`make deb` in the SDK checkout)
sudo dpkg -i dstereo-cam_<version>+<platform>_<arch>.deb
```

**2. Build the ROS 2 package**

```bash
cd ros2
source /opt/ros/humble/setup.bash     # or: source /opt/ros/jazzy/setup.bash
colcon build --packages-select dstereo_cam
source install/setup.bash
```

When building next to a checkout instead of an installed SDK, CMake picks up the headers from `core/include` and locates `libdstereocam` by name. If the layout differs, point CMake at the two paths explicitly:

```bash
colcon build --packages-select dstereo_cam --cmake-args \
  -DDSC_LIBRARY=/path/to/libdstereocam.so \
  -DDSC_INCLUDE_DIR=/path/to/include
```

## Running the node

```bash
# Run the node directly
ros2 run dstereo_cam dstereo_cam_node --ros-args -p device:=A1P

# Or use the base launch file (recommended)
ros2 launch dstereo_cam dstereo_cam.launch.py device:=A1P
```

The executable is `dstereo_cam_node` and the node name is `dstereo_cam`. The launch files require `device` because each camera model has its own bus, I2C address and IMU configuration; the node itself falls back to its own defaults. Invalid parameters or a failed SDK initialization make the node log an error and exit.

## Topics

Each enabled stream (`native`, `rectify`) publishes under `/camera/<stream>`:

| Topic | Type | Notes |
| --- | --- | --- |
| `/camera/<stream>/left` | `sensor_msgs/Image` | Left eye, `nv12` |
| `/camera/<stream>/right` | `sensor_msgs/Image` | Right eye, `nv12` |
| `/camera/<stream>/combined` | `sensor_msgs/Image` | Only when that stream's stitch layout is not `none` |
| `/camera/<stream>/left/camera_info` | `sensor_msgs/CameraInfo` | Left eye intrinsics, sized for one eye; only when the stream has calibration |
| `/camera/<stream>/right/camera_info` | `sensor_msgs/CameraInfo` | Right eye intrinsics; `P[3]` carries the baseline; only when the stream has calibration |

For example, with both streams enabled and a stitch layout set, the names are `/camera/native/left`, `/camera/native/right`, `/camera/native/combined`, `/camera/rectify/left`, `/camera/rectify/right`, `/camera/rectify/combined`, and the two `camera_info` topics per stream. There is no `camera_info` topic for a combined image.

The node also publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/imu` | `sensor_msgs/Imu` | Angular velocity and linear acceleration; not published on devices without an IMU |
| `/tf_static` | `tf2_msgs/TFMessage` | Static transforms rooted at the physical left camera (`camera_link`) |

Physical calibration comes from the hardware EEPROM or the raw image supplied via `eeprom_file`. Each arrow below points from parent to child; the transform gives the child's pose in its parent.

- `camera_link` → `camera_left_link` (identity) → `camera_right_link`: only published with Native enabled; the right-eye pose uses valid physical stereo extrinsics. A Rectify-only node publishes neither Native frame. The root still represents the physical left camera.
- `camera_link` → `camera_rectify_left` → `camera_rectify_right`: published when Rectify is enabled and calibrated, even if Native is off.
- `camera_link` → `imu_link`: published only when an IMU is detected and its physical extrinsics are valid.

## Parameters

The base launch accepts the following arguments; each maps one-to-one to a node parameter of the same name. An empty size follows the camera model (GS130W is landscape; the other models are portrait).

| Parameter | Default | Meaning |
| --- | --- | --- |
| `device` | (required by launch) | Camera model: `GS130W`, `GS130WI`, `A1` or `A1P` |
| `eeprom_file` | empty | Raw `.bin` EEPROM image to use instead of the hardware EEPROM |
| `fps` | `30` | Camera frame rate |
| `odr` | `200` | IMU sample rate, in Hz |
| `native_enable` | `true` | Enable the native stream |
| `native_width` | empty (1088 portrait / 1280 landscape) | Native output width per eye |
| `native_height` | empty (1280 portrait / 1088 landscape) | Native output height per eye |
| `native_stitch` | `left_right` | `none` / `left_right` / `right_left` / `top_bottom` / `bottom_top` |
| `rectify_enable` | `true` | Enable the rectify stream |
| `rectify_width` | empty (1088 portrait / 1280 landscape) | Rectify output width per eye |
| `rectify_height` | empty (1280 portrait / 1088 landscape) | Rectify output height per eye |
| `rectify_stitch` | `left_right` | `none` / `left_right` / `right_left` / `top_bottom` / `bottom_top` |

When the node is run directly, its own defaults are the same except for the stitch layouts (`none`) and the empty sizes (1088×1280). Width and height must be even positive integers; the SDK validates the model-specific limits and fails initialization otherwise.

## Features

- **Hardware rectification**: the rectify stream is undistorted and rectified by the SDK on the GDC hardware; the node itself does no image processing.
- **Dual streams**: native and rectify streams can be enabled and sized independently, each with its own stitch layout (separate eyes or 4 stitched layouts).
- **CameraInfo**: each calibrated output stream uses its own per-eye intrinsics and image size (`R` is identity). The left eye has `P[3] = 0`; the right eye uses `P[3] = fx * Tx + cx * Tz`, where `T` is the translation of that stream's left-to-right coordinate transform.
- **Optional IMU**: angular velocity and linear acceleration are published when the device has an IMU; `orientation` is marked unavailable following the `sensor_msgs/Imu` convention.
- **Standard interfaces**: images, camera information, inertial data and static transforms are published as standard messages; no custom message types are used.
- **QoS**: RELIABLE with a history of 10 images and 400 IMU samples. The history is also the retransmit window, about ten image periods and one second of IMU samples.

Not implemented: zero-copy (`hbm_img_msgs` over shared memory), custom messages, IMU filtering, dynamic parameters, and multi-device synchronisation.

## Launch files

### 1. `dstereo_cam.launch.py` — base startup and parameter mapping

```bash
ros2 launch dstereo_cam dstereo_cam.launch.py device:=A1P
ros2 launch dstereo_cam dstereo_cam.launch.py device:=A1P native_width:=544 native_height:=448
ros2 launch dstereo_cam dstereo_cam.launch.py --show-args      # list every argument and default
```

The launch file declares the target type of every argument (integer or boolean), so a value typed on the command line is converted to the type the node expects before it is passed down.

### 2. `dstereo_cam_websocket.launch.py` — web preview

```bash
ros2 launch dstereo_cam dstereo_cam_websocket.launch.py device:=A1P
ros2 launch dstereo_cam dstereo_cam_websocket.launch.py device:=A1P view:=native_independent
```

This includes the base launch (so every camera argument is accepted here) and starts `hobot_codec` (`nv12` → `jpeg`) and `websocket` nodes (which also bring up nginx). It serves one image mode; open the page in a browser:

```text
http://<board-ip>:8000
```

- `view` is `auto` (default), `rectify_combined`, `rectify_independent`, `native_combined` or `native_independent`.
- `auto` picks the first available mode in this order: `rectify_combined`, `rectify_independent`, `native_combined`, `native_independent`.
- A combined mode needs that stream's stitch layout to be set; an independent mode needs the stream enabled.
- An independent mode puts the left eye on channel 0 and the right eye on channel 1; combined modes use channel 0.
- JPEG topics are `/image_jpeg_<stream>_<eye>` (for example `/image_jpeg_rectify_combined` or `/image_jpeg_native_left`).

The only launch arguments of its own are `device` and `view`; the camera arguments are those of the base launch.

### 3. `dstereo_cam_stereonet.launch.py` — stereo depth

```bash
ros2 launch dstereo_cam dstereo_cam_stereonet.launch.py
```

This includes the base launch (with `stitch` pinned to `top_bottom`, because `hobot_stereonet` requires the left eye in the top half) and starts the `hobot_stereonet` depth model and its visualisation node. The coloured depth view is likewise watched in the browser:

```text
http://<board-ip>:8000
```

It requires `hobot_stereonet` (TROS) to be installed. Its parameters are:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `device` | (required) | Camera model, e.g. `A1P`; forwarded to the base launch |
| `stereonet_model` | per platform | Model file under the platform's model directory, or an absolute path |

The model's per-eye input size is read from the file with `hrt_model_exec`, and the camera rectify stream is configured to that size with a top-bottom stitch. Rectified frames go straight to StereoNet: its own rectification is disabled (`calib_method:=none`) and the camera calibration comes from the camera_info topics. Results stay on the topics and on the web page and are not saved to disk.

| Platform | Default model | Model directory |
| --- | --- | --- |
| X5 | `DStereoV2.4_int8_544_448.bin` | `hobot_stereonet/config` |
| S100 | `dstereo_s100_320_640_352_v2.4.hbm` | `hobot_stereonet/model` |
| S600 | `S600_DStereoV2.4_352x640.hbm` | `hobot_stereonet/model` (source build) |

On RDK S600, the packaged `tros-jazzy-hobot-stereonet` 2.4.6 predates the S600 tensor-stride handling and ships no S600 model. Build `hobot_stereonet` from source with `-DPLATFORM_S600=ON` and source that workspace before launching; the packaged `tros-jazzy-hobot-stereonet` can stay installed for its other files.

```bash
source /opt/tros/jazzy/setup.bash
mkdir -p ~/hobot_stereonet_ws/src
git clone https://github.com/D-Robotics/hobot_stereonet.git ~/hobot_stereonet_ws/src/hobot_stereonet
cd ~/hobot_stereonet_ws
colcon build --packages-select hobot_stereonet --cmake-args -DPLATFORM_S600=ON
source install/setup.bash
```

The build installs the S600 models under `hobot_stereonet/model`. Install `git-lfs`, or copy `model/s600/*.hbm` into the source tree, if the model files were cloned as LFS pointers. Source the overlay (and the `dstereo_cam` workspace) before starting the camera launch.
