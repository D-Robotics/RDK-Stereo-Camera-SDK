"""Python equivalents of the C presets in core/include/dstereo_cam_define.h.

Mirrors ``DSC_CONFIG_*`` in ``core/include/dstereo_cam_define.h``.  One function
per C macro, setting exactly what that macro sets, so the two can be compared
line by line.

The returned dict is a normal :func:`dstereo_cam.config` dict, so a caller may
change any field (sizes, stitch layout, EEPROM file) before handing it to
:class:`dstereo_cam.Device`.

A field a macro leaves out stays at its C zero-initialisation here as well: the
presets without an IMU have no ``.imu_fifo``, so that queue keeps the zeroed
``depth = 0`` and ``DROP_NEW``.  The SDK accepts that because its depth check
only applies when ``imu_config.bus_num`` is non-zero.
"""

from ._abi import library_platform
from ._config import config
from ._types import CameraIndex, FifoMode, StereoLayout


def DSC_CONFIG_RDKX5_GS130W(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 6], left_addr=0x33, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file=None,
        native_vflow_enable=True,
        native_output_width=1280, native_output_height=1088,
        rectify_vflow_enable=True,
        rectify_output_width=1280, rectify_output_height=1088,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={4: 2, 6: 0},
        bus_reset_gpio={4: 351, 6: 353},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[4, 6], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKX5_GS130WI(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 6], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file=None,
        native_vflow_enable=True,
        native_output_width=1088, native_output_height=1280,
        rectify_vflow_enable=True,
        rectify_output_width=1088, rectify_output_height=1280,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={4: 2, 6: 0},
        bus_reset_gpio={4: 351, 6: 353},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[4, 6], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[4, 6], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

def DSC_CONFIG_RDKX5_A1(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 6], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file=None,
        native_vflow_enable=True,
        native_output_width=1088, native_output_height=1280,
        rectify_vflow_enable=True,
        rectify_output_width=1088, rectify_output_height=1280,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={4: 2, 6: 0},
        bus_reset_gpio={4: 351, 6: 353},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[4, 6], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKX5_A1P(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 6], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file=None,
        native_vflow_enable=True,
        native_output_width=1088, native_output_height=1280,
        rectify_vflow_enable=True,
        rectify_output_width=1088, rectify_output_height=1280,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={4: 2, 6: 0},
        bus_reset_gpio={4: 351, 6: 353},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[4, 6], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[4, 6], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

def DSC_CONFIG_RDKX5_YG_U211A(fps, odr):
    values = DSC_CONFIG_RDKX5_GS130W(fps, odr)
    values["camera_config"]["bus"] = [6, 4]
    return values

def DSC_CONFIG_RDKS100_GS130W(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[1, 2], left_addr=0x33, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        native_vflow_enable=True,
        native_output_width=1280, native_output_height=1088,
        rectify_vflow_enable=True,
        rectify_output_width=1280, rectify_output_height=1088,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={1: 0, 2: 1},
        bus_reset_gpio={1: 502, 2: 494},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[1, 2], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKS100_GS130WI(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[1, 2], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        native_vflow_enable=True,
        native_output_width=1088, native_output_height=1280,
        rectify_vflow_enable=True,
        rectify_output_width=1088, rectify_output_height=1280,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={1: 0, 2: 1},
        bus_reset_gpio={1: 502, 2: 494},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[1, 2], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[1, 2], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

def DSC_CONFIG_RDKS100_A1(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[1, 2], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        native_vflow_enable=True,
        native_output_width=1088, native_output_height=1280,
        rectify_vflow_enable=True,
        rectify_output_width=1088, rectify_output_height=1280,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={1: 0, 2: 1},
        bus_reset_gpio={1: 502, 2: 494},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[1, 2], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKS100_A1P(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[1, 2], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        native_vflow_enable=True,
        native_output_width=1088, native_output_height=1280,
        rectify_vflow_enable=True,
        rectify_output_width=1088, rectify_output_height=1280,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={1: 0, 2: 1},
        bus_reset_gpio={1: 502, 2: 494},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[1, 2], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[1, 2], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

def DSC_CONFIG_RDKS100_YG_U211A(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[1, 2], left_addr=0x33, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        native_vflow_enable=True,
        native_output_width=1280, native_output_height=1088,
        rectify_vflow_enable=True,
        rectify_output_width=1280, rectify_output_height=1088,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={1: 0, 2: 1},
        bus_reset_gpio={1: 502, 2: 494},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[1, 2], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKS600_GS130W(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 5], left_addr=0x33, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        native_vflow_enable=True,
        native_output_width=1280, native_output_height=1088,
        rectify_vflow_enable=True,
        rectify_output_width=1280, rectify_output_height=1088,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={4: 4, 5: 5},
        bus_reset_gpio={4: 411, 5: 412},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[4, 5], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKS600_GS130WI(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 5], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        native_vflow_enable=True,
        native_output_width=1088, native_output_height=1280,
        rectify_vflow_enable=True,
        rectify_output_width=1088, rectify_output_height=1280,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={4: 4, 5: 5},
        bus_reset_gpio={4: 411, 5: 412},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[4, 5], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[4, 5], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

def DSC_CONFIG_RDKS600_A1(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 5], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        native_vflow_enable=True,
        native_output_width=1088, native_output_height=1280,
        rectify_vflow_enable=True,
        rectify_output_width=1088, rectify_output_height=1280,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={4: 4, 5: 5},
        bus_reset_gpio={4: 411, 5: 412},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[4, 5], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKS600_A1P(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 5], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        native_vflow_enable=True,
        native_output_width=1088, native_output_height=1280,
        rectify_vflow_enable=True,
        rectify_output_width=1088, rectify_output_height=1280,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={4: 4, 5: 5},
        bus_reset_gpio={4: 411, 5: 412},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[4, 5], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[4, 5], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

def DSC_CONFIG_RDKS600_YG_U211A(fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 5], left_addr=0x33, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        native_vflow_enable=True,
        native_output_width=1280, native_output_height=1088,
        rectify_vflow_enable=True,
        rectify_output_width=1280, rectify_output_height=1088,
        native_stereo_layout=StereoLayout.NONE,
        rectify_stereo_layout=StereoLayout.NONE,
        bus_mipi_rx={4: 4, 5: 5},
        bus_reset_gpio={4: 411, 5: 412},
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=[], addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16, gyro_fsr_dps=2000,
        bw_sel=1,
    )
    values["eeprom_config"].update(bus=[4, 5], addr=0x50, from_file=None)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values


PRESETS = {
    ("RDKX5", "GS130W"): DSC_CONFIG_RDKX5_GS130W,
    ("RDKX5", "GS130WI"): DSC_CONFIG_RDKX5_GS130WI,
    ("RDKX5", "A1"): DSC_CONFIG_RDKX5_A1,
    ("RDKX5", "A1P"): DSC_CONFIG_RDKX5_A1P,
    ("RDKX5", "YG_U211A"): DSC_CONFIG_RDKX5_YG_U211A,
    ("RDKS100", "GS130W"): DSC_CONFIG_RDKS100_GS130W,
    ("RDKS100", "GS130WI"): DSC_CONFIG_RDKS100_GS130WI,
    ("RDKS100", "A1"): DSC_CONFIG_RDKS100_A1,
    ("RDKS100", "A1P"): DSC_CONFIG_RDKS100_A1P,
    ("RDKS100", "YG_U211A"): DSC_CONFIG_RDKS100_YG_U211A,
    ("RDKS600", "GS130W"): DSC_CONFIG_RDKS600_GS130W,
    ("RDKS600", "GS130WI"): DSC_CONFIG_RDKS600_GS130WI,
    ("RDKS600", "A1"): DSC_CONFIG_RDKS600_A1,
    ("RDKS600", "A1P"): DSC_CONFIG_RDKS600_A1P,
    ("RDKS600", "YG_U211A"): DSC_CONFIG_RDKS600_YG_U211A,
}


def preset(device, fps=30, odr=200):
    """Return the configuration dict of the C preset for this platform/device.

    Both flows are enabled at the preset's default size with no stitch layout;
    the caller may change those fields afterwards.
    """
    platform = library_platform()
    try:
        make = PRESETS[(platform, device)]
    except KeyError:
        raise ValueError(
            "unsupported platform/device: %s %s" % (platform, device)
        ) from None
    return make(fps, odr)
