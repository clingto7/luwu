#!/usr/bin/env python3
"""Capture XGO IMU before and after one supervised, bounded yaw turn.

Stream to the Pi:
    ssh -F robotdog.ssh.conf robotdog 'python3 - --speed 10 --duration 1' \
      < scripts/capture_robotdog_turn_imu.py

XGO construction sends reset/action 255. The driver has no command
acknowledgement; this records sensor readings and the command timing only.
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import time


PREFIX = "@@XGOIMU@@"


def emit(event: str, **fields: object) -> None:
    print(PREFIX + json.dumps({"event": event, **fields}, ensure_ascii=False), flush=True)


def timeout(_signum: int, _frame: object) -> None:
    raise TimeoutError("XGO IMU capture timed out")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed", type=float, default=10.0)
    parser.add_argument("--duration", type=float, default=1.0)
    args = parser.parse_args()
    if not math.isfinite(args.speed) or not 0 < abs(args.speed) <= 100:
        parser.error("speed magnitude must be in (0, 100]")
    if not math.isfinite(args.duration) or not 0.1 <= args.duration <= 2:
        parser.error("duration must be in [0.1, 2] seconds")

    signal.signal(signal.SIGALRM, timeout)
    signal.alarm(15)
    dog = None
    try:
        from xgolib import XGO

        emit("connecting", port="/dev/ttyAMA0", note="XGO constructor sends reset/action 255")
        dog = XGO(port="/dev/ttyAMA0")
        emit("before", time_ns=time.time_ns(), yaw=dog.read_yaw(), imu=dog.read_imu())
        start_ns = time.time_ns()
        emit("motion_start", time_ns=start_ns, method="turn", speed=args.speed,
             duration_s=args.duration)
        dog.turn(args.speed, runtime=args.duration)
        emit("motion_end", time_ns=time.time_ns())
        emit("after", time_ns=time.time_ns(), yaw=dog.read_yaw(), imu=dog.read_imu())
    except BaseException as exc:
        emit("error", error=type(exc).__name__, message=str(exc))
        raise
    finally:
        signal.alarm(0)
        if dog is not None:
            try:
                dog.stop()
                emit("stop_sent", time_ns=time.time_ns())
            finally:
                if getattr(dog, "ser", None) is not None and dog.ser.is_open:
                    dog.ser.close()
        emit("closed", time_ns=time.time_ns())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
