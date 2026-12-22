"""Python equivalents of the C presets in core/include/dstereo_cam_define.h.

Mirrors ``DSC_CONFIG_*`` in ``core/include/dstereo_cam_define.h``.  One function
per C macro, setting exactly what that macro sets, so the two can be compared
line by line.

A field a macro leaves out stays at its C zero-initialisation here as well:
the presets without an IMU have no ``.imu_fifo``, so that queue keeps the zeroed
``depth = 0`` and ``DROP_NEW``.  The SDK accepts that because its depth check
only applies when ``imu_config.bus_num`` is non-zero.
"""

from ._abi import library_platform
from ._config import config
from ._types import CameraIndex, FifoMode, StereoLayout


def DSC_CONFIG_RDKX5_GS130W(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 6], left_addr=0x33, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file=None,
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[4, 6], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKX5_GS130WI(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 6], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file=None,
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[4, 6], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

def DSC_CONFIG_RDKX5_A1(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 6], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file=None,
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[4, 6], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKX5_A1P(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 6], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file=None,
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[4, 6], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

def DSC_CONFIG_RDKS100_GS130W(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[1, 2], left_addr=0x33, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[1, 2], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKS100_GS130WI(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[1, 2], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[1, 2], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

def DSC_CONFIG_RDKS100_A1(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[1, 2], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[1, 2], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKS100_A1P(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[1, 2], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[1, 2], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

def DSC_CONFIG_RDKS600_GS130W(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 5], left_addr=0x33, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[4, 5], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKS600_GS130WI(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 5], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[4, 5], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

def DSC_CONFIG_RDKS600_A1(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 5], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[4, 5], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=0, mode=FifoMode.DROP_NEW)
    return values

def DSC_CONFIG_RDKS600_A1P(mode, width, height, fps, odr):
    values = config()
    values["camera_config"].update(
        bus=[4, 5], left_addr=0x30, right_addr=0x32,
        sensor_width=1088, sensor_height=1280, fps=fps,
        line_length=1400, frame_length=1500,
        tuning_file="lib_sc132gs_linear.so",
        output_width=width, output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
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
    values["eeprom_config"].update(bus=[4, 5], addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    values["imu_fifo"].update(depth=1024, mode=FifoMode.DROP_OLD)
    return values

PRESETS = {
    ("RDKX5", "GS130W"):    DSC_CONFIG_RDKX5_GS130W,
    ("RDKX5", "GS130WI"):   DSC_CONFIG_RDKX5_GS130WI,
    ("RDKX5", "A1"):        DSC_CONFIG_RDKX5_A1,
    ("RDKX5", "A1P"):       DSC_CONFIG_RDKX5_A1P,
    ("RDKS100", "GS130W"):  DSC_CONFIG_RDKS100_GS130W,
    ("RDKS100", "GS130WI"): DSC_CONFIG_RDKS100_GS130WI,
    ("RDKS100", "A1"):      DSC_CONFIG_RDKS100_A1,
    ("RDKS100", "A1P"):     DSC_CONFIG_RDKS100_A1P,
    ("RDKS600", "GS130W"):  DSC_CONFIG_RDKS600_GS130W,
    ("RDKS600", "GS130WI"): DSC_CONFIG_RDKS600_GS130WI,
    ("RDKS600", "A1"):      DSC_CONFIG_RDKS600_A1,
    ("RDKS600", "A1P"):     DSC_CONFIG_RDKS600_A1P,
}


def preset(device, mode, width, height, fps, odr):
    platform = library_platform()
    try:
        make = PRESETS[(platform, device)]
    except KeyError:
        raise ValueError(
            "unsupported platform/device: %s %s" % (platform, device)
        ) from None
    return make(mode, width, height, fps, odr)
