"""Python equivalents of the C presets in core/include/dstereo_cam_define.h."""

from typing import NamedTuple

from ._abi import library_platform
from ._config import config
from ._types import CameraIndex, FifoMode, StereoLayout


class _Board(NamedTuple):
    camera_buses: tuple[int, ...]
    mipi_rx: tuple[tuple[int, int], ...]
    reset_gpio: tuple[tuple[int, int], ...]
    sensor_buses: tuple[int, ...]  # IMU/EEPROM buses for GS130WI and the A1 series
    tuning_file: str | None


class _Module(NamedTuple):
    left_addr: int
    has_imu: bool
    eeprom_on_camera_buses: bool


_BOARDS = {
    "RDKX5": _Board((4, 6), ((4, 2), (6, 0)), ((4, 351), (6, 353)), (4, 6), None),
    "RDKS100": _Board((1, 2), ((1, 0), (2, 1)), (), (2,), "lib_sc132gs_linear.so"),
    "RDKS600": _Board((4, 5), ((4, 4), (5, 5)), ((4, 411), (5, 412)), (5,), "lib_sc132gs_linear.so"),
}

_MODULES = {
    "GS130W": _Module(left_addr=0x33, has_imu=False, eeprom_on_camera_buses=True),
    "GS130WI": _Module(left_addr=0x30, has_imu=True, eeprom_on_camera_buses=False),
    "A1": _Module(left_addr=0x30, has_imu=False, eeprom_on_camera_buses=False),
    "A1P": _Module(left_addr=0x30, has_imu=True, eeprom_on_camera_buses=False),
}


def preset(device, mode, width, height, fps, odr):
    """Return a fresh config for the loaded SDK's platform and camera model.

    Width and height are in pixels, fps is the camera frame rate, and odr is the
    IMU rate in Hz. The result can be edited before passing it to Device.
    """
    platform = library_platform()
    try:
        board = _BOARDS[platform]
        module = _MODULES[device]
    except KeyError:
        raise ValueError("unsupported platform/device: %s %s" % (platform, device)) from None

    values = config()
    values["camera_config"].update(
        bus=list(board.camera_buses),
        left_addr=module.left_addr,
        right_addr=0x32,
        sensor_width=1088,
        sensor_height=1280,
        fps=fps,
        line_length=1400,
        frame_length=1500,
        tuning_file=board.tuning_file,
        output_width=width,
        output_height=height,
        mode=mode,
        stereo_layout=StereoLayout.NONE,
        bus_mipi_rx=dict(board.mipi_rx),
        bus_reset_gpio=dict(board.reset_gpio),
        fsync_camera=CameraIndex.RIGHT,
    )
    values["imu_config"].update(
        bus=list(board.sensor_buses) if module.has_imu else [],
        addr=0x68,
        odr_hz=odr,
        accel_fsr_g=16,
        gyro_fsr_dps=2000,
        bw_sel=0,
    )
    eeprom_buses = board.camera_buses if module.eeprom_on_camera_buses else board.sensor_buses
    values["eeprom_config"].update(bus=list(eeprom_buses), addr=0x50)
    values["camera_fifo"].update(depth=4, mode=FifoMode.DROP_OLD)
    # The C presets leave this FIFO zero-initialized when there is no IMU.
    values["imu_fifo"].update(
        depth=1024 if module.has_imu else 0,
        mode=FifoMode.DROP_OLD if module.has_imu else FifoMode.DROP_NEW,
    )
    return values
