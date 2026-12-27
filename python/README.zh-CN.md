# RDK 双目相机 SDK —— Python 接口

**简体中文** | [English](README.md)

> 基于 `ctypes` 的绑定，图像以 NumPy 数组返回，IMU 数据和标定参数分别以 `ImuPacket` 和 `Calibration` 对象返回。

## 概述

`dstereo_cam` 是 `libdstereocam` 的 Python 接口。它用 `ctypes` 镜像 C ABI，直接返回 numpy 数组，因此采集循环只需要几行普通 Python。绑定本身不做图像处理、立体匹配或滤波，也不打包原生库。

| 项目 | 说明 |
| --- | --- |
| Python | 3.10 及以上 |
| 原生库 | `libdstereocam.so`（`dstereo-cam` 包） |
| 运行时依赖 | `numpy` |
| 类型提示 | 自带 `py.typed` 与 `__init__.pyi` |
| 平台 | RDK X5、RDK S100、RDK S600 |

## 型号预设

`preset()` 与 C 预设保持一致，主要型号如下。

| 型号 | IMU | RDK X5 | RDK S100 | RDK S600 |
| --- | --- | --- | --- | --- |
| GS130W | 无 | 支持 | 支持 | 支持 |
| GS130WI | 有，ICM-42688-P | 支持 | 支持 | 支持 |
| A1 | 无 | 支持 | 支持 | 支持 |
| A1P | 有，ICM-42607-C | 支持 | 支持 | 支持 |

## 依赖

- Python 3.10 及以上，以及 `numpy`（>= 1.20）。
- 与本绑定版本匹配的 `libdstereocam`。wheel **不包含**原生库；由于绑定直接镜像 C 结构体，两者版本必须兼容。绑定按以下顺序查找原生库：

  1. 环境变量 `DSC_LIB`
  2. `ldconfig`（通过 `ctypes.util.find_library`）
  3. 默认搜索路径上的 `libdstereocam.so`

  首次加载时，若能获取已安装的 Python 包版本，绑定会检查原生库版本。原生库比 Python 包旧时发出警告，比 Python 包新时拒绝加载。`library_version()` 与 `library_platform()` 返回实际加载到的版本与平台。

## 安装

**1. 先安装原生库**

```bash
# 检查是否已安装
dpkg -s dstereo-cam

# 未安装时，从仓库根目录安装 core 构建出的 deb（以 S100 为例）
sudo dpkg -i "core/out/dstereo-cam_$(cat VERSION)+RDKS100_$(dpkg --print-architecture).deb"
```

**2. 构建并安装绑定**

```bash
# 在板端构建（需要已安装 setuptools 与 wheel）
cd python && bash build-wheel.sh

# 安装刚构建出的 wheel
python3 -m pip install dist/dstereo_cam-*.whl
```

脚本使用 `pip wheel --no-deps --no-build-isolation` 构建，使用板端已有的 `setuptools` 与 `wheel`。版本取自仓库根目录的 `VERSION`，因此需要在仓库检出里构建。构建前或执行 `bash build-wheel.sh clean` 时会删除 `build/`、`dist/` 与 `dstereo_cam.egg-info/`。

## 快速开始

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

`preset()` 会为已知硬件填好所有字段；如果想自己填，`config()` 返回同样结构但字段全空的字典。两种情况下它都是普通嵌套字典，可以在传给 `Device` 之前修改：

```python
config["camera_config"]["native_stereo_layout"] = dstereo_cam.StereoLayout.TOP_BOTTOM
# 之后 read_image(VflowType.NATIVE) 返回 {"stitched": Image}，而不是 {"left": ..., "right": ...}
```

两路流各自有尺寸和拼接方式：`native_*` 与 `rectify_*`。`read_image(VflowType.RECTIFY)` 返回矫正流帧，`calibration(VflowType.RECTIFY)` 返回对应的虚拟内外参。

使用上面未拼接示例中已读取的标定和左目图像：

```python
print(calibration.camera_left.K, calibration.install_angle)

import cv2
bgr = cv2.cvtColor(images["left"], cv2.COLOR_YUV2BGR_NV12)
```

型号名不是平台参数：`preset()` 从已加载的原生库里读取平台，和 C 的 `DSC_CONFIG` 宏行为一致。没有对应预设的硬件会抛 `ValueError`，而宏的行为是打印到 stderr 并退出。

## API

`read_image()` 与 `read_imu()` 在底层读取返回非 `DSC_OK` 时都返回 `None`，仅凭 `None` 无法区分队列为空和硬件故障。初始化、启动或查询标定时，SDK 返回的错误会抛出 `DSCError`。

### 模块级

| 名称 | 说明 |
| --- | --- |
| `preset(device, fps=30, odr=200)` | 为已知硬件返回填好的配置 |
| `config()` | 返回空配置，所有字段未设置 |
| `library_version()` / `library_platform()` | 已加载的 `libdstereocam` 的版本与平台 |
| `package_version()` / `__version__` | 构建 wheel 时记录的版本，未安装时为 `None` |

### Device

| 成员 | 说明 |
| --- | --- |
| `Device(config)` | 校验配置、初始化硬件、探测 IMU |
| `start()` / `stop()` | 开始与结束采集；`start()` 返回 `self` |
| `close()` | 停止采集并释放全部资源，可安全重复调用 |
| `closed`、`layout(vflow_type)` | 设备是否已释放、某一路流的拼接方式 |
| `imu_name`、`imu_info`、`eeprom_name`、`eeprom_info` | 标识字符串，不存在时为 `None` |
| `available_frames(vflow_type)`、`available_stereo_frames(vflow_type)`、`available_imu()` | 队列深度；未开流时为 `0` |
| `read_image(vflow_type)` | 返回 `{"stitched": Image}` 或 `{"left": Image, "right": Image}`，无数据时为 `None` |
| `read_imu()` | 返回一个 `ImuPacket`，无数据时为 `None` |
| `wait_frames(timeout_ms)`, `wait_imu(timeout_ms)` | 阻塞等待新数据；有数据为 `True`，超时或未在采集为 `False` |
| `calibration(vflow_type)` | 某一路流的完整双目与 IMU 标定 |
| `camera_intrinsics(camera, vflow_type)`、`imu_intrinsics()` | 某一路流的单目内参，或 IMU 内参 |
| `relative_R(from_frame, to_frame, vflow_type)`、`relative_T(from_frame, to_frame, vflow_type)` | 两个参考坐标系之间的旋转 `(3, 3)` 与平移 `(3,)` |
| `convert_calibration(ref_frame, R, T, vflow_type)` | 切换指定流的参考坐标系，保持各设备之间的相对位姿不变 |

`relative_R`/`relative_T`/`convert_calibration` 接受 `ReferenceFrame`；`R` 必须 9 个值、`T` 必须 3 个值，长度不对会在调用 C 之前抛 `ValueError`。可选的 `vflow_type` 默认都是 `VflowType.NATIVE`。

### 数据类型

| 类型 | 说明 |
| --- | --- |
| `Image` | `np.ndarray` 子类，形状 `(height * 3 // 2, width)`，`uint8`；携带 `timestamp_ns`、`sys_timestamp_ns`（同一瞬间的内核 `CLOCK_REALTIME`，未上报时为 `0`）、`width`、`height`，并提供零拷贝视图 `y_plane()` / `uv_plane()` |
| `ImuPacket` | `accel` `(3,)` m/s²、`gyro` `(3,)` rad/s、`temp` ℃、`is_fsync`、`timestamp_ns` |
| `CameraIntrinsics` | `fx`、`fy`、`cx`、`cy`、`K` `(3, 3)`、`dist_coeffs` `(8,)`、`dist_model` |
| `ImuIntrinsics` | 加速度计与陀螺仪的轴间耦合、刻度、零偏、噪声与随机游走 |
| `Calibration` | 两目内参、`R` / `T` 位姿，以及 `install_angle` |
| `DSCError` | 调用失败：`.code`、`.reason`、`.func`；`RuntimeError` 的子类 |
| 枚举 | `ErrorCode`、`VflowType`、`CameraIndex`、`StereoLayout`、`FifoMode`、`DistModel`、`ReferenceFrame` |

## 配置

配置是一个普通嵌套字典，分五节，与 `dsc_config_t` 逐字段对应。`preset()` 会为已知硬件填好全部字段，只有特殊场景才需要自己构造。

| 节 | 字段 |
| --- | --- |
| `camera_config` | `bus`、`left_addr`、`right_addr`、`sensor_width`、`sensor_height`、`fps`、`line_length`、`frame_length`、`tuning_file`、`native_vflow_enable`、`native_output_width`、`native_output_height`、`rectify_vflow_enable`、`rectify_output_width`、`rectify_output_height`、`native_stereo_layout`、`rectify_stereo_layout`、`bus_mipi_rx`、`bus_reset_gpio`、`fsync_camera` |
| `imu_config` | `bus`、`addr`、`odr_hz`、`accel_fsr_g`、`gyro_fsr_dps`、`bw_sel`、`fsync_falling_edge` |
| `eeprom_config` | `bus`、`addr`、`from_file` |
| `camera_fifo` | `depth`、`mode` |
| `imu_fifo` | `depth`、`mode` |

- `bus_mipi_rx` 与 `bus_reset_gpio` 分别是 `{总线号: MIPI RX 号}` 和 `{总线号: 复位 GPIO 号}` 形式的字典。字典中没有 `bus_num` 字段，其值为 `len(bus)`。
- `imu_config.fsync_falling_edge` 初值为 `False`（所有预设都在触发脉冲的上升沿锁存 FSYNC）。置 `True` 则在下降沿锁存；SDK 会把触发脉宽加回去，IMU 时间戳仍落在相机时间戳所用的上升沿上。
- `tuning_file` 与 `from_file` 是路径字符串或 `None`；`None` 分别表示不加载调优文件、读取硬件 EEPROM，这对 SDK 是有意义的取值，而不是"未设置"。`from_file` 须指向原始 `.bin` EEPROM 镜像。
- 其余字段取 `None` 都会在构造 `Device` 时被拒绝，避免悄悄停留在零值。

## 特性

- **numpy 原生帧**：一帧就是形状 `(height * 3 // 2, width)` 的 `np.ndarray`，`y_plane()` / `uv_plane()` 是零拷贝视图，数据出 SDK 时不复制。
- **明确的缓冲区归属**：SDK 用 `malloc` 分配帧并转移所有权；`Image` 在最后一个引用消失时释放，因此只要还有视图或切片存活，帧就有效。
- **时间戳不随切片丢失**：`timestamp_ns` 与 `sys_timestamp_ns` 由 `Image` 及其视图携带。返回普通 `numpy.ndarray` 的操作（例如 `cv2.cvtColor`）会丢掉它们，所以要先读时间戳。
- **非阻塞读取**：`read_image()` 与 `read_imu()` 未读到数据时返回 `None`，无需等待下一帧或下一个采样。需要阻塞等待时，先调用 `wait_frames()` 或 `wait_imu()`。
- **枚举值**：由 `_abi.py` 按 `dstereo_cam.h` 定义，导入时无需加载原生库。
- **安全的生命周期**：`Device` 是上下文管理器，未关闭时会发 `ResourceWarning`；关闭过程中的失败不会掩盖正在传播的异常。
- **带类型提示**：包内提供 `py.typed` 与 `__init__.pyi`，编辑器与类型检查器能看到完整 API。

不提供：图像处理、立体匹配、IMU 滤波、录制，以及超出 `libdstereocam` 自身报告范围的设备发现。

## 硬件测试

`test/test_dstereo_cam.py` 是硬件测试而不是单元测试：它会走一遍公开 API、测量队列深度，并把采集到的帧写成 PNG。

```bash
cd python
python3 -m pip install '.[test]'                     # 测试需要 OpenCV
python3 test/test_dstereo_cam.py GS130WI 30 200
python3 test/test_dstereo_cam.py GS130WI 30 200 --native 544x448 --rectify 544x448 --stitch top_bottom --output-dir dsc_images_stitched
```

位置参数依次是 `device`、`fps`、`odr`。`--native`、`--rectify`、`--stitch` 用于修改预设默认值；两路流都会测试。可直接从源码运行，无需先安装 Python 包，但需要原生库和双目相机。未检测到 IMU 时跳过 IMU 采集测试。帧默认写到 `dsc_images/`，可用 `--output-dir` 指定其它目录。`--overwrite` 会先删除目标目录下已有的 `*.png`。
