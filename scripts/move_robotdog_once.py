#!/usr/bin/env python3
"""Prepare one short, low-speed XGO motion command for the robot dog.

The script is a dry run unless --execute is supplied. It is intended to be
streamed to the Pi, where xgolib is installed:

    ssh -F robotdog.ssh.conf robotdog 'python3 - --help' < scripts/move_robotdog_once.py
    ssh -F robotdog.ssh.conf robotdog 'python3 - forward --execute' < scripts/move_robotdog_once.py

Important: xgolib.XGO.__init__ itself sends reset/action 255 before the
requested movement. This script announces that before constructing XGO.
"""

from __future__ import annotations

import argparse
import time


MAX_SPEED = 3.0
MAX_YAW_SPEED = 10.0
MAX_DURATION = 1.0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "direction",
        choices=("forward", "backward", "left", "right", "yaw_positive", "yaw_negative"),
    )
    parser.add_argument("--speed", type=float, default=2.0, help="XGO velocity units; max 3 for translation, 10 for yaw")
    parser.add_argument("--duration", type=float, default=0.2, help="seconds; range is 0.05 to 1.0")
    parser.add_argument("--execute", action="store_true", help="open XGO and send the command")
    args = parser.parse_args()
    speed_limit = MAX_YAW_SPEED if args.direction.startswith("yaw_") else MAX_SPEED
    if not 0.1 <= args.speed <= speed_limit:
        parser.error(f"--speed must be between 0.1 and {speed_limit:g}")
    if not 0.05 <= args.duration <= MAX_DURATION:
        parser.error(f"--duration must be between 0.05 and {MAX_DURATION:g}")
    return args


def main() -> int:
    args = parse_args()
    sign = -1.0 if args.direction in ("backward", "right", "yaw_negative") else 1.0
    value = sign * args.speed
    method = {
        "forward": "move_x",
        "backward": "move_x",
        "left": "move_y",
        "right": "move_y",
        "yaw_positive": "turn",
        "yaw_negative": "turn",
    }[args.direction]

    plan = {
        "method": method,
        "velocity": value,
        "duration_s": args.duration,
        "limits": {"speed": MAX_YAW_SPEED if method == "turn" else MAX_SPEED, "duration_s": MAX_DURATION},
    }
    if not args.execute:
        print({"mode": "dry_run", "plan": plan})
        print("No robot connection or command was made. Add --execute to run on the Pi.")
        return 0

    print("Opening XGO on /dev/ttyAMA0. Its constructor first sends reset/action 255.", flush=True)
    from xgolib import XGO

    dog = XGO(port="/dev/ttyAMA0")
    try:
        print({"mode": "execute", "plan": plan}, flush=True)
        print({"event": "motion_start", "time_ns": time.time_ns()}, flush=True)
        getattr(dog, method)(value, runtime=args.duration)
    finally:
        try:
            dog.stop()
            print({"event": "stop_sent", "time_ns": time.time_ns()}, flush=True)
        finally:
            if getattr(dog, "ser", None) is not None and dog.ser.is_open:
                dog.ser.close()
    print("Motion command ended; stop commands sent and serial port closed.", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
