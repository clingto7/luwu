#!/usr/bin/env python3
"""Read a short YDLIDAR T-mini Plus sample on the robot dog's Raspberry Pi.

Run on the Pi (the SDK is bundled with Luwu OS):
    python3 read_robotdog_lidar.py --duration 2

The scanner motor is started while sampling and always stopped on exit. This
script never opens the robot's motion-control serial port.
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


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=2.0, help="scan duration in seconds (max 10)")
    parser.add_argument("--points", action="store_true", help="include every point in each frame")
    parser.add_argument("--aggregate", action="store_true", help="print one aggregate summary instead of every frame")
    args = parser.parse_args()
    if not 0.1 <= args.duration <= 10:
        parser.error("--duration must be between 0.1 and 10 seconds")
    return args


def _timeout(_signum: int, _frame: object) -> None:
    raise TimeoutError("lidar read timed out")


def main() -> int:
    args = parse_args()
    sys.path.insert(0, str(SDK_DIR))
    import ydlidar  # provided by the robot's Luwu OS image

    signal.signal(signal.SIGALRM, _timeout)
    signal.alarm(15)
    laser = None
    start_attempted = False
    frames: list[dict[str, object]] = []
    try:
        ydlidar.os_init()
        laser = ydlidar.CYdLidar()
        options = (
            (ydlidar.LidarPropSerialPort, os.environ.get("ROBOTDOG_LIDAR_DEVICE", "/dev/ttyUSB0")),
            (ydlidar.LidarPropIgnoreArray, ""),
            (ydlidar.LidarPropSerialBaudrate, 230400),
            # The bundled Luwu app and this device's working SDK path use
            # TYPE_TRIANGLE. TYPE_TOF fails checksum validation on this build.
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
                raise RuntimeError(f"YDLidar rejected configuration option {option}")

        try:
            laser.enableGlassNoise(False)
            laser.enableSunNoise(False)
        except AttributeError:
            pass

        if not laser.initialize():
            raise RuntimeError(f"YDLidar initialize failed: {laser.DescribeError()}")
        start_attempted = True
        if not laser.turnOn():
            raise RuntimeError(f"YDLidar start failed: {laser.DescribeError()}")
        end_at = time.monotonic() + args.duration
        while time.monotonic() < end_at:
            scan = ydlidar.LaserScan()
            if not laser.doProcessSimple(scan):
                continue

            points = [
                {
                    "range_m": float(point.range),
                    "angle_rad": float(point.angle),
                    "angle_deg": math.degrees(float(point.angle)),
                    "intensity": float(point.intensity),
                }
                for point in scan.points
                if 0.05 <= point.range <= 64.0
            ]
            record: dict[str, object] = {
                "stamp": int(scan.stamp),
                "stamp_wall_delta_ms": round((time.time_ns() - int(scan.stamp)) / 1_000_000, 3),
                "scan_frequency_hz": float(scan.scanFreq),
                "sample_rate_khz": float(scan.sampleRate),
                "reported_size": int(scan.size),
                "raw_point_count": len(scan.points),
                "valid_point_count": len(points),
                "config": {
                    "min_angle_rad": float(scan.config.min_angle),
                    "max_angle_rad": float(scan.config.max_angle),
                    "angle_increment_rad": float(scan.config.angle_increment),
                    "scan_time_s": float(scan.config.scan_time),
                    "time_increment_s": float(scan.config.time_increment),
                    "min_range_m": float(scan.config.min_range),
                    "max_range_m": float(scan.config.max_range),
                },
            }
            if args.points:
                record["points"] = points
            elif points:
                record["range_m_min_max"] = [
                    min(p["range_m"] for p in points),
                    max(p["range_m"] for p in points),
                ]
                record["angle_deg_min_max"] = [
                    min(p["angle_deg"] for p in points),
                    max(p["angle_deg"] for p in points),
                ]
                record["sample_points"] = points[:5]
            frames.append(record)
    finally:
        signal.alarm(0)
        if laser is not None:
            try:
                if start_attempted:
                    laser.turnOff()
            finally:
                laser.disconnecting()

    if args.aggregate:
        frequencies = [float(f["scan_frequency_hz"]) for f in frames]
        periods = [1.0 / float(f["config"]["scan_time_s"]) for f in frames
                   if float(f["config"]["scan_time_s"]) > 0]
        increments = [float(f["config"]["angle_increment_rad"]) for f in frames]
        counts = [int(f["valid_point_count"]) for f in frames]
        ranges = [f["range_m_min_max"] for f in frames if "range_m_min_max" in f]
        stamps = [float(f["stamp_wall_delta_ms"]) for f in frames]
        output = {
            "sdk_mode": "TYPE_TRIANGLE (bundled working mode)",
            "frame_count": len(frames),
            "scan_frequency_hz_min_median_max": ([min(frequencies), statistics.median(frequencies), max(frequencies)] if frequencies else []),
            "frequency_from_scan_time_hz_min_median_max": ([min(periods), statistics.median(periods), max(periods)] if periods else []),
            "sample_rate_khz": sorted({float(f["sample_rate_khz"]) for f in frames}),
            "raw_point_count_per_frame": sorted({int(f["raw_point_count"]) for f in frames}),
            "valid_point_count_min_median_max": ([min(counts), statistics.median(counts), max(counts)] if counts else []),
            "angle_increment_deg": [math.degrees(min(increments)), math.degrees(max(increments))] if increments else [],
            "range_m_min_max": ([min(r[0] for r in ranges), max(r[1] for r in ranges)] if ranges else []),
            "stamp_wall_delta_ms_min_median_max": ([min(stamps), statistics.median(stamps), max(stamps)] if stamps else []),
        }
    else:
        output = {"sdk_mode": "TYPE_TRIANGLE (bundled working mode)", "frame_count": len(frames), "frames": frames}
    print(json.dumps(output, ensure_ascii=False))
    return 0 if frames else 1


if __name__ == "__main__":
    raise SystemExit(main())
