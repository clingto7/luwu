#!/usr/bin/env python3
"""Run LiDAR-only BreezySLAM on the robot; never opens motion control.

Stream to the Pi after deploying the repository's vendored BreezySLAM build:

    ssh -F robotdog.ssh.conf robotdog \
      'PYTHONPATH=/home/pi/robotdog-breezyslam/python python3 -u - --duration 10' \
      < scripts/run_robotdog_odometry.py

For supervised web navigation, ``--continuous`` runs until SIGTERM/SIGINT.

Pose is relative to the first scan, in the algorithm's local LiDAR frame.
The LiDAR-to-body translation and pose-axis signs have not been calibrated.
This is an experimental pose stream, not yet validated for autonomous control.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import statistics
import sys
import time
from pathlib import Path


SDK_DIR = Path("/opt/luwu-os/libs/ydlidar_sdk")
EVENT_PREFIX = "@@ODOM@@"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=10.0, help="seconds; range 0.1..120")
    parser.add_argument("--continuous", action="store_true", help="run until SIGTERM/SIGINT")
    parser.add_argument("--points", action="store_true", help="include raw scan points in each frame")
    args = parser.parse_args()
    if not args.continuous and not 0.1 <= args.duration <= 120:
        parser.error("--duration must be between 0.1 and 120 seconds")
    return args


STOP_REQUESTED = False


def timeout(_signum: int, _frame: object) -> None:
    raise TimeoutError("LiDAR odometry run timed out")


def request_stop(_signum: int, _frame: object) -> None:
    global STOP_REQUESTED
    STOP_REQUESTED = True


def emit(record: dict[str, object]) -> None:
    print(EVENT_PREFIX + json.dumps(record, ensure_ascii=False), flush=True)


def ranges_mm(points: list[dict[str, float]]) -> tuple[list[int], int]:
    bins: list[list[int]] = [[] for _ in range(360)]
    for point in points:
        angle = point["angle_deg"]
        distance = point["range_m"]
        if abs(angle) <= 20 or not 0.18 <= distance <= 4.5:
            continue
        bins[round(angle + 180) % 360].append(round(distance * 1000))
    # With hole_width_mm=100, positive values below 50 are ignored by
    # BreezySLAM. Zero means free space and would misrepresent the blind wedge.
    return [int(statistics.median(values)) if values else 1 for values in bins], sum(bool(values) for values in bins)


def configure_laser(ydlidar: object) -> object:
    laser = ydlidar.CYdLidar()
    options = (
        (ydlidar.LidarPropSerialPort, "/dev/ttyUSB0"),
        (ydlidar.LidarPropIgnoreArray, ""),
        (ydlidar.LidarPropSerialBaudrate, 230400),
        (ydlidar.LidarPropLidarType, ydlidar.TYPE_TRIANGLE),
        (ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL),
        (ydlidar.LidarPropSampleRate, 4),
        (ydlidar.LidarPropIntenstiyBit, 8),
        (ydlidar.LidarPropFixedResolution, True),
        (ydlidar.LidarPropReversion, False),
        (ydlidar.LidarPropInverted, False),
        (ydlidar.LidarPropAutoReconnect, True),
        (ydlidar.LidarPropSingleChannel, False),
        (ydlidar.LidarPropIntenstiy, True),
        (ydlidar.LidarPropSupportMotorDtrCtrl, False),
        (ydlidar.LidarPropSupportHeartBeat, False),
        (ydlidar.LidarPropMaxAngle, 180.0),
        (ydlidar.LidarPropMinAngle, -180.0),
        (ydlidar.LidarPropMaxRange, 64.0),
        (ydlidar.LidarPropMinRange, 0.05),
        (ydlidar.LidarPropScanFrequency, 10.0),
    )
    for option, value in options:
        if not laser.setlidaropt(option, value):
            raise RuntimeError(f"YDLIDAR rejected configuration option {option}")
    try:
        laser.enableGlassNoise(False)
        laser.enableSunNoise(False)
    except AttributeError:
        pass
    return laser


def main() -> int:
    args = parse_args()
    sys.path.insert(0, str(SDK_DIR))
    import ydlidar
    from breezyslam.algorithms import RMHC_SLAM
    from breezyslam.sensors import Laser

    signal.signal(signal.SIGALRM, timeout)
    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGHUP, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    if not args.continuous:
        signal.alarm(math.ceil(args.duration) + 15)
    laser = None
    started = False
    frame_count = 0
    try:
        ydlidar.os_init()
        laser = configure_laser(ydlidar)
        if not laser.initialize():
            raise RuntimeError(f"YDLIDAR initialize failed: {laser.DescribeError()}")
        started = True
        if not laser.turnOn():
            raise RuntimeError(f"YDLIDAR start failed: {laser.DescribeError()}")
        # Let the local SSH supervisor terminate this exact remote reader if
        # the stream stalls or the browser asks us to stop before the bound.
        emit({"event": "started", "pid": os.getpid()})

        odom = RMHC_SLAM(Laser(360, 10, 360, 5000), 600, 6,
                         hole_width_mm=100, random_seed=42,
                         sigma_xy_mm=40, sigma_theta_degrees=5,
                         max_search_iter=1000)
        origin = None
        end_at = None if args.continuous else time.monotonic() + args.duration
        while (end_at is None or time.monotonic() < end_at) and not STOP_REQUESTED:
            scan = ydlidar.LaserScan()
            if not laser.doProcessSimple(scan):
                continue
            points = [
                {"angle_deg": math.degrees(float(point.angle)),
                 "range_m": float(point.range),
                 "intensity": float(point.intensity)}
                for point in scan.points
                if 0.05 <= point.range <= 64.0
            ]
            distances, valid_bins = ranges_mm(points)
            compute_start = time.perf_counter()
            odom.update(distances)
            compute_ms = (time.perf_counter() - compute_start) * 1000
            x_mm, y_mm, yaw_deg = odom.getpos()
            if origin is None:
                origin = x_mm, y_mm, yaw_deg
            record: dict[str, object] = {
                "event": "frame", "frame_id": "lidar_local", "index": frame_count,
                "stamp": int(scan.stamp),
                "valid_points": len(points), "valid_bins": valid_bins,
                "scan_frequency_hz": float(scan.scanFreq),
                "compute_ms": round(compute_ms, 3),
                "x_m": round((x_mm - origin[0]) / 1000, 4),
                "y_m": round((y_mm - origin[1]) / 1000, 4),
                "yaw_deg": round(yaw_deg - origin[2], 3),
            }
            if args.points:
                record["points"] = points
            emit(record)
            frame_count += 1
    finally:
        signal.alarm(0)
        if laser is not None:
            try:
                if started:
                    laser.turnOff()
            finally:
                laser.disconnecting()
    emit({"event": "done", "frame_count": frame_count})
    return 0 if frame_count else 1


if __name__ == "__main__":
    raise SystemExit(main())
