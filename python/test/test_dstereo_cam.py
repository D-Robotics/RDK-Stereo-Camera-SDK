"""DSC hardware test.

Usage on the board, from the ``python/`` directory:

    python3 test/test_dstereo_cam.py GS130WI 30 200

It runs straight from the checkout, installed or not.  It walks the public API
once and prints what it finds: configuration, device identity, calibration of
both flows, extrinsics, and then a short capture run that saves the frames as
PNG.

Optional arguments change the preset defaults: ``--native WxH`` and
``--rectify WxH`` set the per-eye output sizes, ``--stitch LAYOUT`` applies a
stitch layout (none, left_right, right_left, top_bottom, bottom_top) to both
flows.

It drives the real camera, so this is a hardware test rather than a unit test.
Sections that need hardware this unit may not have are skipped with a note
rather than failing the run, so the script still reaches the camera.
"""

import argparse
import sys
import time
from pathlib import Path

# Only this file's directory is on sys.path when a script is run by path, so the
# package next to it is added explicitly; that is what keeps the sample usable
# from a checkout that was never installed.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402 - needs the path above
import dstereo_cam  # noqa: E402 - needs the path above


SEPARATOR = "=" * 72
CAMERA_ROUNDS = 10
IMU_ROUNDS = 10
DEFAULT_OUTPUT_DIR = "dsc_images"

FLOWS = (
    dstereo_cam.VflowType.NATIVE,
    dstereo_cam.VflowType.RECTIFY,
)

LAYOUTS = {
    "none": dstereo_cam.StereoLayout.NONE,
    "left_right": dstereo_cam.StereoLayout.LEFT_RIGHT,
    "right_left": dstereo_cam.StereoLayout.RIGHT_LEFT,
    "top_bottom": dstereo_cam.StereoLayout.TOP_BOTTOM,
    "bottom_top": dstereo_cam.StereoLayout.BOTTOM_TOP,
}


def section(title):
    print("\n" + SEPARATOR)
    print(title)
    print(SEPARATOR)


def parse_size(text):
    width, _, height = text.lower().partition("x")
    return int(width), int(height)


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Walk the dsc public API once against real hardware.",
    )
    parser.add_argument("device", help="camera model, GS130W, GS130WI, A1 or A1P")
    parser.add_argument("fps", type=int, help="camera frames per second")
    parser.add_argument("odr", type=int, help="IMU output data rate, in Hz")
    parser.add_argument(
        "--native",
        type=parse_size,
        default=None,
        help="native flow per-eye size as WxH (default: preset)",
    )
    parser.add_argument(
        "--rectify",
        type=parse_size,
        default=None,
        help="rectify flow per-eye size as WxH (default: preset)",
    )
    parser.add_argument(
        "--stitch",
        choices=sorted(LAYOUTS),
        default="none",
        help="stitch layout applied to both flows (default: none)",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path(DEFAULT_OUTPUT_DIR),
        help="where the PNG frames are written (default: %(default)s)",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="write into a non-empty output directory",
    )
    return parser.parse_args(argv)


def prepare_output_dir(path, overwrite):
    """Make the PNG directory, refusing to clobber unrelated files."""
    if path.exists() and not path.is_dir():
        raise SystemExit("%s exists and is not a directory" % path)
    if path.is_dir() and any(path.iterdir()) and not overwrite:
        raise SystemExit(
            "%s is not empty; pass --overwrite to write into it anyway" % path
        )
    path.mkdir(parents=True, exist_ok=True)
    for previous in path.glob("*.png"):
        previous.unlink()
    return path


# ---------------------------------------------------------------------------
# Capture helpers
# ---------------------------------------------------------------------------


def queued_images(device, flow):
    if device.layout(flow) != dstereo_cam.StereoLayout.NONE:
        return device.available_stereo_frames(flow)
    return device.available_frames(flow)


def wait_for_frame(device, flow, timeout_ms=1000):
    """Wait until one flow has a frame; a wake may have been for another flow."""
    while True:
        if queued_images(device, flow) > 0:
            return True
        if not device.wait_frames(timeout_ms):
            return False


def wait_for_imu(device, timeout_ms=1000):
    while True:
        if device.available_imu() > 0:
            return True
        if not device.wait_imu(timeout_ms):
            return False


def next_image(device, flow):
    """Wait for the next frame of flow, then take it."""
    if not wait_for_frame(device, flow):
        raise RuntimeError(
            "no %s frame: wait timed out, or capture stopped/faulted" % flow.name
        )
    return device.read_image(flow)


def next_imu(device):
    if not wait_for_imu(device):
        raise RuntimeError("no IMU packet: wait timed out, or capture stopped/faulted")
    return device.read_imu()


def imu_fill_rate(device, seconds):
    """How fast the IMU queue fills over a window."""
    before = device.available_imu()
    start = time.time()
    time.sleep(seconds)
    elapsed = time.time() - start
    return (device.available_imu() - before) / elapsed


def collect_frames(device, flow, count):
    """Read ``count`` frames of flow as they arrive, without per-frame work."""
    if device.layout(flow) != dstereo_cam.StereoLayout.NONE:
        while device.available_stereo_frames(flow) > 0:
            device.read_image(flow)
    else:
        while device.available_frames(flow) > 0:
            device.read_image(flow)

    timestamps = []
    for _ in range(count):
        if not wait_for_frame(device, flow):
            raise RuntimeError("%s stopped delivering frames" % flow.name)
        images = device.read_image(flow)
        timestamps.append(next(iter(images.values())).timestamp_ns)
    return timestamps


def collect_imu(device, count):
    """Read ``count`` IMU packets as they arrive, starting from an empty queue."""
    while device.available_imu() > 0:
        device.read_imu()

    timestamps = []
    for _ in range(count):
        if not wait_for_imu(device):
            raise RuntimeError("IMU stopped delivering packets")
        timestamps.append(device.read_imu().timestamp_ns)
    return timestamps


def rate_from(timestamps):
    """Rate from the median gap, so a burst of queued samples cannot distort it."""
    if len(timestamps) < 2:
        return 0.0
    gaps = sorted(
        (timestamps[i + 1] - timestamps[i]) / 1e9
        for i in range(len(timestamps) - 1)
    )
    median = gaps[len(gaps) // 2]
    return 1.0 / median if median > 0 else 0.0


# ---------------------------------------------------------------------------
# Report sections
# ---------------------------------------------------------------------------


def report_calibration(device, flow):
    """Print the intrinsic data of one flow and return its calibration."""
    left = device.camera_intrinsics(dstereo_cam.CameraIndex.LEFT, flow)
    right = device.camera_intrinsics(dstereo_cam.CameraIndex.RIGHT, flow)
    imu = device.imu_intrinsics()

    print("%s left intrinsics:\n" % flow.name, left.K)
    print("left distortion:", left.dist_model.name, left.dist_coeffs)
    print("%s right intrinsics:\n" % flow.name, right.K)
    print("right distortion:", right.dist_model.name, right.dist_coeffs)
    print("accelerometer misalign:\n", imu.accel_misalign)
    print("accelerometer scale:", imu.accel_scale)
    print("accelerometer bias:", imu.accel_bias)
    print("accelerometer noise:", imu.accel_noise)
    print("accelerometer random walk:", imu.accel_random_walk)
    print("gyroscope misalign:\n", imu.gyro_misalign)
    print("gyroscope scale:", imu.gyro_scale)
    print("gyroscope bias:", imu.gyro_bias)
    print("gyroscope noise:", imu.gyro_noise)
    print("gyroscope random walk:", imu.gyro_random_walk)

    return device.calibration(flow)


def report_extrinsics(device, flow):
    """Every device pose relative to every other one, both ways, for one flow."""
    for source in dstereo_cam.ReferenceFrame:
        for target in dstereo_cam.ReferenceFrame:
            print("%s %s -> %s" % (flow.name, source.name, target.name))
            print("  R =")
            print(device.relative_R(source, target, flow))
            print("  T =")
            print(device.relative_T(source, target, flow))


def capture_camera(device, flow, output_dir):
    """Save CAMERA_ROUNDS frames of one flow as PNG and report the rate."""
    timestamps = []
    for index in range(CAMERA_ROUNDS):
        if device.layout(flow) != dstereo_cam.StereoLayout.NONE:
            depth = device.available_stereo_frames(flow)
        else:
            depth = device.available_frames(flow)
        print("%s round %d: queue depth=%d" % (flow.name, index + 1, depth))
        images = next_image(device, flow)
        timestamps.append(next(iter(images.values())).timestamp_ns)
        for name, image in images.items():
            bgr = cv2.cvtColor(image, cv2.COLOR_YUV2BGR_NV12)
            output = output_dir / ("%s_%s_%02d.png" % (flow.name.lower(), name, index + 1))
            if not cv2.imwrite(str(output), bgr):
                raise RuntimeError("failed to save %s" % output)
            print(
                " %s: shape=%s dtype=%s timestamp_ns=%d y_plane=%s png=%s"
                % (
                    name,
                    image.shape,
                    image.dtype,
                    image.timestamp_ns,
                    image.y_plane().shape,
                    output,
                )
            )

    print(
        "%s rate from %d frames with PNG saving: %.1f Hz (limited by the PNG"
        " write, not the sensor; the queue caps at a few frames and drops the rest)"
        % (flow.name.lower(), len(timestamps), rate_from(timestamps))
    )


def capture_imu(device):
    """Print IMU_ROUNDS packets and report the achieved rate."""
    timestamps = []
    for index in range(IMU_ROUNDS):
        depth = device.available_imu()
        packet = next_imu(device)
        delta_ms = (
            (packet.timestamp_ns - timestamps[-1]) / 1e6 if timestamps else 0.0
        )
        timestamps.append(packet.timestamp_ns)
        print(
            "round %d: queue depth=%d delta_ms=%.3f timestamp_ns=%d"
            " accel=%s gyro=%s temp=%.2f fsync=%s"
            % (
                index + 1,
                depth,
                delta_ms,
                packet.timestamp_ns,
                packet.accel,
                packet.gyro,
                packet.temp,
                packet.is_fsync,
            )
        )

    print(
        "imu rate from %d packets: %.1f Hz"
        % (len(timestamps), rate_from(timestamps))
    )


def report_waits(device):
    """Exercise the wait API: a real arrival, a short deadline, and a stopped device."""
    start = time.monotonic()
    arrived = device.wait_frames(2000)
    elapsed_ms = (time.monotonic() - start) * 1000.0
    print("wait_frames(2000) during capture: %s in %.1f ms" % (arrived, elapsed_ms))
    if not arrived:
        raise RuntimeError("wait_frames did not see a frame during capture")

    start = time.monotonic()
    timed_out = not device.wait_frames(50)
    elapsed_ms = (time.monotonic() - start) * 1000.0
    # The result depends on whether the previous wake left an unseen arrival;
    # either way the call must return by the deadline.
    print(
        "wait_frames(50) deadline: returned in %.1f ms (no new arrival=%s)"
        % (elapsed_ms, timed_out)
    )
    if elapsed_ms > 1000:
        raise RuntimeError("wait_frames overslept its 50 ms deadline")

    if device.imu_name:
        start = time.monotonic()
        arrived = device.wait_imu(2000)
        elapsed_ms = (time.monotonic() - start) * 1000.0
        print("wait_imu(2000) during capture: %s in %.1f ms" % (arrived, elapsed_ms))
        if not arrived:
            raise RuntimeError("wait_imu did not see a packet during capture")

    device.stop()
    start = time.monotonic()
    stopped = not device.wait_frames(1000)
    elapsed_ms = (time.monotonic() - start) * 1000.0
    print(
        "wait_frames(1000) after stop: no arrival=%s in %.1f ms"
        % (stopped, elapsed_ms)
    )
    if not stopped or elapsed_ms > 1000:
        raise RuntimeError("a stopped device did not wake the frame wait")
    if device.wait_imu(1000):
        raise RuntimeError("a stopped device returned an IMU arrival")


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)

    section("Configuration")
    print("device:", args.device)
    print("fps:", args.fps)
    print("imu odr:", args.odr)
    print("stitch:", args.stitch)
    print("python package:", dstereo_cam.__version__)
    print("libdstereocam:", dstereo_cam.library_version(), "(%s)" % dstereo_cam.library_platform())

    config = dstereo_cam.preset(args.device, args.fps, args.odr)
    camera = config["camera_config"]
    if args.native:
        camera["native_output_width"], camera["native_output_height"] = args.native
    if args.rectify:
        camera["rectify_output_width"], camera["rectify_output_height"] = args.rectify
    camera["native_stereo_layout"] = LAYOUTS[args.stitch]
    camera["rectify_stereo_layout"] = LAYOUTS[args.stitch]
    print("native size: %dx%d" % (camera["native_output_width"], camera["native_output_height"]))
    print("rectify size: %dx%d" % (camera["rectify_output_width"], camera["rectify_output_height"]))

    with dstereo_cam.Device(config) as dev:
        section("Device")
        for flow in FLOWS:
            print("%s layout: %s" % (flow.name, dev.layout(flow).name))
        print("imu name:", dev.imu_name)
        print("eeprom name:", dev.eeprom_name)
        if dev.imu_info:
            print("imu info:\n", dev.imu_info)
        if dev.eeprom_info:
            print("eeprom info:\n", dev.eeprom_info)

        section("Reads before start")
        for flow in FLOWS:
            print("read_image(%s): %r" % (flow.name, dev.read_image(flow)))
        print("read_imu(): %r" % dev.read_imu())

        section("Calibration")
        calibrations = {}
        for flow in FLOWS:
            try:
                calibrations[flow] = report_calibration(dev, flow)
            except dstereo_cam.DSCError as error:
                print("no calibration available for %s: %s" % (flow.name, error))

        section("Extrinsics")
        if not calibrations:
            print("skipped, no calibration")
        else:
            for flow in calibrations:
                report_extrinsics(dev, flow)
            calibration = calibrations[FLOWS[0]]
            dev.convert_calibration(
                dstereo_cam.ReferenceFrame.IMU,
                calibration.imu_R,
                calibration.imu_T,
            )
            print("reference frame moved to the IMU")

        dev.start()
        section("Streaming")

        print(
            "queue depth at start: native=%d rectify=%d imu=%d"
            % (
                dev.available_frames(dstereo_cam.VflowType.NATIVE),
                dev.available_frames(dstereo_cam.VflowType.RECTIFY),
                dev.available_imu(),
            )
        )
        time.sleep(1.0)
        print(
            "queue depth after 1 s: native=%d rectify=%d imu=%d"
            % (
                dev.available_frames(dstereo_cam.VflowType.NATIVE),
                dev.available_frames(dstereo_cam.VflowType.RECTIFY),
                dev.available_imu(),
            )
        )

        if dev.imu_name is None:
            print("no IMU on this unit, skipping the IMU rate")
        else:
            print("imu queue-fill rate over 2 s: %.1f Hz" % imu_fill_rate(dev, 2.0))

        for flow in FLOWS:
            print(
                "%s rate from 20 frames: %.1f Hz"
                % (flow.name.lower(), rate_from(collect_frames(dev, flow, 20)))
            )
        if dev.imu_name:
            print(
                "imu rate from 200 packets: %.1f Hz"
                % rate_from(collect_imu(dev, 200))
            )

        section("Camera")
        output_dir = prepare_output_dir(args.output_dir, args.overwrite)
        print("saving PNG images to:", output_dir.resolve())
        for flow in FLOWS:
            capture_camera(dev, flow, output_dir)

        section("IMU")
        if dev.imu_name is None:
            print("skipped, no IMU on this unit")
        else:
            capture_imu(dev)

        section("Cleanup")
        report_waits(dev)
        dev.stop()
        print("saved PNG count:", len(list(output_dir.glob("*.png"))))

    print("closed after the with block:", dev.closed)
    print("DSC test passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
