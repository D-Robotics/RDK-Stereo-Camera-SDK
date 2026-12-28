# RDK 双目相机 SDK —— ROS 2 接口

**简体中文** | [English](README.md)

> 轻量的 ROS 2 驱动，直接调用 SDK 的 C 接口，把 RDK 双目摄像头及其板载 IMU 送到 ROS 2 话题上。

## 概述

`dstereo_cam` 把 RDK 双目摄像头和 IMU 以**标准 ROS 2 消息**发布。节点直接调用 SDK 的 C 接口（链接 `libdstereocam.so`），自身不做图像处理、立体匹配或滤波；`rectify` 流的去畸变与立体矫正由 SDK 在 GDC 硬件上完成。

| 项目 | 说明 |
| --- | --- |
| 语言 | C++17（节点）+ C99（SDK 预设桥接） |
| 构建 | `ament_cmake` / `colcon` |
| 平台 | RDK X5、RDK S100、RDK S600 |
| 依赖 | ROS 2 Humble 或 Jazzy、`libdstereocam.so` |

## 型号预设

节点直接展开 `device` 选择的 C 预设，不单独维护 ROS 预设表，主要型号如下。

| 型号 | IMU | RDK X5 | RDK S100 | RDK S600 |
| --- | --- | --- | --- | --- |
| GS130W | 无 | 支持 | 支持 | 支持 |
| GS130WI | 有，ICM-42688-P | 支持 | 支持 | 支持 |
| A1 | 无 | 支持 | 支持 | 支持 |
| A1P | 有，ICM-42607-C | 支持 | 支持 | 支持 |

上述相机型号在三个平台上均支持。

## 依赖

- **硬件**：一块 RDK 系列开发板与一个双目相机（部分型号带 IMU）。当前支持 **RDK X5**、**RDK S100**、**RDK S600**。
- **ROS 2**：Humble 或 Jazzy。先 source 板上安装的发行版，TROS 系统上再 source TROS 的 overlay：

  ```bash
  source /opt/ros/*/setup.bash
  if [ -f "/opt/tros/$ROS_DISTRO/setup.bash" ]; then source "/opt/tros/$ROS_DISTRO/setup.bash"; fi
  ```

- **SDK**：`dstereo-cam` 包，提供 `libdstereocam.so`、`libdstereocam.a`、`dstereo_cam.h` 与 `dstereo_cam_define.h`，需要单独安装。
- **hobot_codec**：D-Robotics TROS 功能包，通常 RDK OS 自带，代码仓库见 <https://github.com/D-Robotics/hobot_codec>。
- **websocket**：D-Robotics TROS 功能包，网页预览需要，通常 RDK OS 自带。
- **hobot_stereonet**：D-Robotics TROS 功能包，通常 RDK OS 自带，代码仓库见 <https://github.com/D-Robotics/hobot_stereonet>。

## 构建

**1. 先安装 SDK**

```bash
# 检查是否已安装
dpkg -s dstereo-cam

# 未安装时，从仓库根目录安装 core 构建出的 deb（以 S100 为例）
sudo dpkg -i "core/out/dstereo-cam_$(cat VERSION)+RDKS100_$(dpkg --print-architecture).deb"
```

**2. 构建 ROS 2 包**

```bash
cd ros2
source /opt/ros/*/setup.bash
if [ -f "/opt/tros/$ROS_DISTRO/setup.bash" ]; then source "/opt/tros/$ROS_DISTRO/setup.bash"; fi
colcon build --packages-select dstereo_cam
source install/setup.bash
```

在仓库检出旁构建（而不是已安装的 SDK）时，CMake 会从 `core/include` 取头文件、按名字查找 `libdstereocam`。目录结构不同时可显式指定两个路径：

```bash
colcon build --packages-select dstereo_cam --cmake-args \
  -DDSC_LIBRARY=/path/to/libdstereocam.so \
  -DDSC_INCLUDE_DIR=/path/to/include
```

## 运行节点

```bash
# 直接运行节点
ros2 run dstereo_cam dstereo_cam_node --ros-args -p device:=A1P

# 或使用基础 launch 文件（推荐）
ros2 launch dstereo_cam dstereo_cam.launch.py device:=A1P
```

可执行文件是 `dstereo_cam_node`，节点名是 `dstereo_cam`。launch 文件要求提供 `device`；直接运行节点时使用节点自身的默认值。参数非法或 SDK 初始化失败时，节点会打印错误并退出。

`dstereo_cam.launch.py` 运行独立进程。节点同时是 `rclcpp` component，插件名为 `dstereo_cam::DstereoCamNode`，由 `dstereo_cam_component.launch.py` 放进多线程 component container。`container:=/existing_container` 只能指向已经运行的 `component_container_mt`；进程管理器或单线程 container 不能加载它：

```bash
ros2 launch dstereo_cam dstereo_cam_component.launch.py device:=A1P
ros2 launch dstereo_cam dstereo_cam_component.launch.py device:=A1P container:=/tros_container
```

## 话题

每个启用的流（`native`、`rectify`）都在 `/camera/<stream>` 下发布：

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/camera/<stream>/left` | `sensor_msgs/msg/Image` | 左目，`nv12` |
| `/camera/<stream>/right` | `sensor_msgs/msg/Image` | 右目，`nv12` |
| `/camera/<stream>/combined` | `sensor_msgs/msg/Image` | 仅当该流的 stitch 布局不为 `none` 时发布 |
| `/camera/<stream>/left/camera_info` | `sensor_msgs/msg/CameraInfo` | 左目内参，按单目尺寸；仅当该流有标定时发布 |
| `/camera/<stream>/right/camera_info` | `sensor_msgs/msg/CameraInfo` | 右目内参，投影矩阵的 `p[3] = fx * Tx + cx * Tz`，其中 `T` 为左目到右目的平移；仅当该流有标定时发布 |

例如两路流都启用并设置了 stitch 布局时，话题为 `/camera/native/left`、`/camera/native/right`、`/camera/native/combined`、`/camera/rectify/left`、`/camera/rectify/right`、`/camera/rectify/combined`，以及每路流的两个 `camera_info` 话题。合成帧没有 `camera_info` 话题。

节点还会发布：

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/imu` | `sensor_msgs/msg/Imu` | 角速度与线加速度；无 IMU 的设备不发布 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Native：`camera_link` → `camera_left_link` → `camera_right_link`；Rectify：`camera_link` → `camera_rectify_left` → `camera_rectify_right`；只发布已启用流的分支。矫正分支需要原生和矫正标定；检测到 IMU 且有原生标定时还发布 `camera_link` → `imu_link` |

## 参数

基础 launch 接受以下参数；每个参数与同名节点参数一一对应。尺寸留空时按相机型号选择（GS130W 为横版，其余型号为竖版）。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `device` | （launch 必填） | 相机型号：`GS130W`、`GS130WI`、`A1` 或 `A1P` |
| `eeprom_file` | 空 | 用原始 `.bin` EEPROM 镜像代替硬件 EEPROM |
| `fps` | `30` | 相机帧率 |
| `odr` | `200` | IMU 采样率，单位 Hz |
| `imu_fsync_falling_edge` | `false` | IMU FSYNC 在触发脉冲的下降沿锁存 |
| `native_enable` | `true` | 启用 native 流 |
| `native_width` | 空（竖版 1088 / 横版 1280） | native 单目输出宽度 |
| `native_height` | 空（竖版 1280 / 横版 1088） | native 单目输出高度 |
| `native_stitch` | `left_right` | `none` / `left_right` / `right_left` / `top_bottom` / `bottom_top` |
| `rectify_enable` | `true` | 启用 rectify 流 |
| `rectify_width` | 空（竖版 1088 / 横版 1280） | rectify 单目输出宽度 |
| `rectify_height` | 空（竖版 1280 / 横版 1088） | rectify 单目输出高度 |
| `rectify_stitch` | `left_right` | `none` / `left_right` / `right_left` / `top_bottom` / `bottom_top` |

直接运行节点时，`device` 默认为 `GS130WI`，两路的拼接布局默认为 `none`，单目尺寸默认为 1088×1280。宽度和高度应为符合平台尺寸限制的正偶数。

## 特性

- **硬件矫正**：rectify 流由 SDK 在 GDC 硬件上完成去畸变与立体矫正，节点自身不做图像处理。
- **双流输出**：native 与 rectify 流可独立启用和设置尺寸，各自拥有独立的 stitch 布局（左右目分开，或 4 种拼接布局）。
- **输出标定**：从 EEPROM 或 `.bin` 镜像加载标定后，节点发布两目的 `CameraInfo` 与静态变换。
- **可选 IMU**：设备带 IMU 时发布角速度与线加速度；按 `sensor_msgs/msg/Imu` 惯例把 `orientation` 标为不可用。
- **标准接口**：图像、相机信息、惯导数据与静态变换都使用标准消息，不引入自定义消息。
- **QoS**：图像和 `CameraInfo` 使用 RELIABLE，历史深度为 10；IMU 使用 RELIABLE，历史深度为 400（默认 200 Hz 下约 2 秒）。
- **时间戳**：所有 `header.stamp` 都是相机钟读数经同一个偏移换算到系统钟，图像与 IMU 共用该偏移。帧带内核时钟对时（RDK X5 上 0.3.1 及之后的库），偏移取首帧上报的纯钟差，之后的帧只会把它压低；不带时按最新采样的到达时刻锚定。图像戳为曝光中点估计，IMU 戳已由 SDK 做群延迟补偿，节点自身不做额外补偿。

不提供：零拷贝（共享内存上的 `hbm_img_msgs`）、自定义消息、IMU 滤波、动态参数与多设备同步。

## launch 文件

### 1. `dstereo_cam.launch.py` —— 基础启动与参数映射

```bash
ros2 launch dstereo_cam dstereo_cam.launch.py device:=A1P
ros2 launch dstereo_cam dstereo_cam.launch.py device:=A1P native_width:=544 native_height:=448
ros2 launch dstereo_cam dstereo_cam.launch.py --show-args      # 列出全部参数与默认值
```

launch 文件按参数类型（字符串、整数或布尔值）转换命令行输入，再传给节点。

### 2. `dstereo_cam_component.launch.py` —— component container

```bash
ros2 launch dstereo_cam dstereo_cam_component.launch.py device:=A1P
ros2 launch dstereo_cam dstereo_cam_component.launch.py device:=A1P container:=/tros_container
```

该文件接受与基础 launch 相同的相机参数，把插件 `dstereo_cam::DstereoCamNode` 加载进多线程 component container。`container` 为空时启动 `dstereo_cam_container`；给出名字时加载进那个已经运行的 `component_container_mt`。

### 3. `dstereo_cam_websocket.launch.py` —— 网页预览

```bash
ros2 launch dstereo_cam dstereo_cam_websocket.launch.py device:=A1P
ros2 launch dstereo_cam dstereo_cam_websocket.launch.py device:=A1P view:=native_independent
```

该文件包含基础 launch（因此接受所有相机参数），并额外启动 `hobot_codec`（`nv12` → `jpeg`）与 `websocket` 节点（同时拉起 nginx）。它只提供一种图像模式，在浏览器打开：

```text
http://<板卡 IP>:8000
```

- `view` 取 `auto`（默认）、`rectify_combined`、`rectify_independent`、`native_combined` 或 `native_independent`。
- `auto` 按顺序选第一个可用模式：`rectify_combined`、`rectify_independent`、`native_combined`、`native_independent`。
- 合成模式需要该流的 stitch 布局不为 `none`；分目模式需要该流已启用。
- 分目模式左目走通道 0、右目走通道 1；合成模式走通道 0。
- JPEG 话题为 `/image_jpeg_<stream>_<eye>`（例如 `/image_jpeg_rectify_combined` 或 `/image_jpeg_native_left`）。

它自己的 launch 参数只有 `device` 和 `view`；相机参数与基础 launch 相同。

### 4. `dstereo_cam_stereonet.launch.py` —— 双目深度

```bash
ros2 launch dstereo_cam dstereo_cam_stereonet.launch.py device:=A1P
```

该文件包含基础 launch（设置 `native_enable:=false` 和 `rectify_stitch:=top_bottom`，因为 `hobot_stereonet` 要求左目在上半部分），并启动 `hobot_stereonet` 深度模型与可视化节点。彩色深度图同样在浏览器里查看：

```text
http://<板卡 IP>:8000
```

需要安装 `hobot_stereonet`（TROS）。它自己的参数：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `device` | （必填） | 相机型号，如 `A1P`，转发给基础 launch |
| `stereonet_model` | 按平台 | 平台模型目录下的模型文件，或绝对路径 |

模型文件会用 `hrt_model_exec` 读出单目输入尺寸，相机 rectify 流按该尺寸以 `top_bottom` 拼接输出。校正后的图像直接送入 StereoNet：StereoNet 自己的校正已关闭（`calib_method:=none`），标定参数来自 camera_info 话题。结果只发布到话题和网页，不落盘。

| 平台 | 默认模型 | 模型目录 |
| --- | --- | --- |
| X5 | `DStereoV2.4_int8_544_448.bin` | `hobot_stereonet/config` |
| S100 | `dstereo_s100_320_640_352_v2.4.hbm` | `hobot_stereonet/model` |
| S600 | `S600_DStereoV2.4_352x640.hbm` | `hobot_stereonet/model`（源码编译） |

在 RDK S600 上，TROS 预置的 `tros-jazzy-hobot-stereonet` 2.4.6 早于 S600 的张量 stride 修正，也没有带 S600 模型。请从源码以 `-DPLATFORM_S600=ON` 编译 `hobot_stereonet`，并在启动前 source 该工作空间；预置的 `tros-jazzy-hobot-stereonet` 可保留以提供其它文件。

```bash
source /opt/tros/jazzy/setup.bash
mkdir -p ~/hobot_stereonet_ws/src
git clone https://github.com/D-Robotics/hobot_stereonet.git ~/hobot_stereonet_ws/src/hobot_stereonet
cd ~/hobot_stereonet_ws
colcon build --packages-select hobot_stereonet --cmake-args -DPLATFORM_S600=ON
source install/setup.bash
```

编译会把 S600 模型安装到 `hobot_stereonet/model`。如果克隆时模型只是 LFS 指针，请先安装 `git-lfs`，或把 `model/s600/*.hbm` 复制进源码树。启动相机 launch 前先 source 该 overlay 和 `dstereo_cam` 工作空间。
