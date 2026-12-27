"""The values dsc hands back to the user.

This module never calls the SDK.  It holds the enums a user compares against
and the data classes a user receives.
"""

from __future__ import annotations

import ctypes
import weakref
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from . import _abi


_free = ctypes.CDLL(None).free
_free.argtypes = [ctypes.c_void_p]
_free.restype = None


# ---------------------------------------------------------------------------
# Enums.  The names are the user-facing ones; every value is read out of _abi,
# so they cannot drift from dstereo_cam.h.
# ---------------------------------------------------------------------------


class ErrorCode(IntEnum):
    """Why a call failed; ``OK`` means it did not."""

    OK = _abi.dsc_err_t.DSC_OK
    PARAM_ERROR = _abi.dsc_err_t.DSC_PARAM_ERROR
    UNSUPPORTED = _abi.dsc_err_t.DSC_UNSUPPORTED
    NOT_FOUND = _abi.dsc_err_t.DSC_NOT_FOUND
    HW_ERROR = _abi.dsc_err_t.DSC_HW_ERROR
    TIMEOUT = _abi.dsc_err_t.DSC_TIMEOUT
    THREAD_CLOSED = _abi.dsc_err_t.DSC_THREAD_CLOSED


class VflowType(IntEnum):
    """Which video flow a call refers to."""

    NATIVE = _abi.dsc_vflow_type_t.DSC_VFLOW_TYPE_NATIVE
    RECTIFY = _abi.dsc_vflow_type_t.DSC_VFLOW_TYPE_RECTIFY


class CameraIndex(IntEnum):
    RIGHT = _abi.dsc_camera_index_t.DSC_CAMERA_RIGHT_IDX
    LEFT = _abi.dsc_camera_index_t.DSC_CAMERA_LEFT_IDX


class StereoLayout(IntEnum):
    """How the two eyes are packed into one frame."""

    NONE = _abi.dsc_stereo_layout_t.DSC_STEREO_LAYOUT_NONE
    LEFT_RIGHT = _abi.dsc_stereo_layout_t.DSC_STEREO_LAYOUT_LEFT_RIGHT
    RIGHT_LEFT = _abi.dsc_stereo_layout_t.DSC_STEREO_LAYOUT_RIGHT_LEFT
    TOP_BOTTOM = _abi.dsc_stereo_layout_t.DSC_STEREO_LAYOUT_TOP_BOTTOM
    BOTTOM_TOP = _abi.dsc_stereo_layout_t.DSC_STEREO_LAYOUT_BOTTOM_TOP


class FifoMode(IntEnum):
    """Which sample a full queue throws away."""

    DROP_NEW = _abi.dsc_fifo_mode_t.DSC_FIFO_DROP_NEW
    DROP_OLD = _abi.dsc_fifo_mode_t.DSC_FIFO_DROP_OLD


class DistModel(IntEnum):
    PINHOLE = _abi.dsc_dist_model_t.DSC_DIST_PINHOLE
    FISHEYE = _abi.dsc_dist_model_t.DSC_DIST_FISHEYE


class ReferenceFrame(IntEnum):
    CAMERA_RIGHT = _abi.dsc_reference_frame_t.DSC_REF_CAMERA_RIGHT
    CAMERA_LEFT = _abi.dsc_reference_frame_t.DSC_REF_CAMERA_LEFT
    IMU = _abi.dsc_reference_frame_t.DSC_REF_IMU


# ---------------------------------------------------------------------------
# Camera frames
# ---------------------------------------------------------------------------


class Image(np.ndarray):
    """One NV12 frame, shaped ``(height * 3 // 2, width)``.

    The buffer is allocated by the SDK with ``malloc`` and its ownership passes
    to the caller.  This object frees it once the last reference is gone, so a
    frame stays valid for as long as any view or slice of it is alive.

    Slices and the plane helpers below keep ``timestamp_ns`` and
    ``sys_timestamp_ns``, but any operation that returns a plain
    ``numpy.ndarray`` (``cv2.cvtColor``, for instance) drops them; read the
    timestamps before converting.
    """

    def __new__(cls, raw):
        address = ctypes.cast(raw.data, ctypes.c_void_p).value
        if not address:
            raise ValueError("libdstereocam returned an empty image buffer")
        size = raw.width * raw.height * 3 // 2
        buffer = (ctypes.c_uint8 * size).from_address(address)
        weakref.finalize(buffer, _free, address)
        frame = np.frombuffer(buffer, dtype=np.uint8)
        result = frame.reshape(raw.height * 3 // 2, raw.width).view(cls)
        result._timestamp_ns = int(raw.timestamp_ns)
        result._sys_timestamp_ns = int(raw.sys_timestamp_ns)
        return result

    def __array_finalize__(self, source):
        self._timestamp_ns = getattr(source, "_timestamp_ns", 0)
        self._sys_timestamp_ns = getattr(source, "_sys_timestamp_ns", 0)

    @property
    def timestamp_ns(self):
        """Camera timestamp in nanoseconds."""
        return self._timestamp_ns

    @property
    def sys_timestamp_ns(self):
        """Kernel ``CLOCK_REALTIME`` reading for the instant of ``timestamp_ns``.

        ``0`` when the platform reports no kernel clock pair for the frame; do
        not map camera time onto system time in that case.
        """
        return self._sys_timestamp_ns

    @property
    def width(self):
        return self.shape[1]

    @property
    def height(self):
        return self.shape[0] * 2 // 3

    def y_plane(self):
        """Luma plane, shape ``(height, width)``; a zero-copy view."""
        return self[: self.height]

    def uv_plane(self):
        """Interleaved chroma plane, shape ``(height // 2, width)``; a view."""
        return self[self.height :]


# ---------------------------------------------------------------------------
# IMU
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ImuPacket:
    """One IMU sample."""

    accel: np.ndarray  # (3,) m/s^2
    gyro: np.ndarray  # (3,) rad/s
    temp: float  # degC
    is_fsync: bool  # this packet carries the camera sync pulse
    timestamp_ns: int  # corrected, aligned to the camera clock


# ---------------------------------------------------------------------------
# Calibration
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    K: np.ndarray  # (3, 3)
    dist_coeffs: np.ndarray  # (8,)
    dist_model: DistModel


@dataclass(frozen=True)
class ImuIntrinsics:
    accel_misalign: np.ndarray  # (3, 3)
    accel_scale: np.ndarray  # (3,)
    accel_bias: np.ndarray  # (3,)
    accel_noise: float  # m/s^2/sqrt(Hz)
    accel_random_walk: float  # m/s^3/sqrt(Hz)
    gyro_misalign: np.ndarray  # (3, 3)
    gyro_scale: np.ndarray  # (3,)
    gyro_bias: np.ndarray  # (3,)
    gyro_noise: float  # rad/s/sqrt(Hz)
    gyro_random_walk: float  # rad/s^2/sqrt(Hz)


@dataclass(frozen=True)
class Calibration:
    """Everything the EEPROM knows about this unit.

    The ``R`` / ``T`` pairs are absolute poses in the reference frame: R maps a
    point from that device's frame into the reference frame, T is the matching
    translation in the same frame.  A device's reference frame is defined by
    the EEPROM driver at init.  The rectified flow keeps the reference frame
    but makes the extrinsics virtual (parallel stereo), so the pose differs
    between the native and rectified flows.
    """

    imu: ImuIntrinsics
    camera_left: CameraIntrinsics
    camera_right: CameraIntrinsics
    camera_left_R: np.ndarray  # (3, 3)
    camera_left_T: np.ndarray  # (3,)
    camera_right_R: np.ndarray  # (3, 3)
    camera_right_T: np.ndarray  # (3,)
    imu_R: np.ndarray  # (3, 3)
    imu_T: np.ndarray  # (3,)
    install_angle: int  # camera mounting angle, degrees
