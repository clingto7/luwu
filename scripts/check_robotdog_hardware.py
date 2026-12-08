#!/usr/bin/env python3
"""Check one Pi's LiDAR, odometry and (optionally) supervised XGO motion.

Run from the repository root on the robot Pi. No service or SSH agent is needed.
The --motion option requires an interactive confirmation before constructing XGO.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
LIDAR = Path(os.environ.get("ROBOTDOG_LIDAR_DEVICE", "/dev/ttyUSB0"))
XGO = Path(os.environ.get("ROBOTDOG_XGO_DEVICE", "/dev/ttyAMA0"))
BREEZY = Path(os.environ.get("ROBOTDOG_BREEZY_PYTHON", str(ROOT / "third_party/BreezySLAM/python")))
SDK = Path("/opt/luwu-os/libs/ydlidar_sdk")
PREFIX = "@@ODOM@@"


def result(name: str, ok: bool, **details: Any) -> dict[str, Any]:
    item = {"check": name, "ok": ok, **details}
    print(("PASS" if ok else "FAIL") + f" {name}: " + json.dumps(details, ensure_ascii=False), flush=True)
    return item


def preflight() -> dict[str, Any]:
    devices = {"lidar": str(LIDAR), "xgo": str(XGO)}
    missing = [name for name, path in (("lidar", LIDAR), ("xgo", XGO))
               if not path.exists() or not os.access(path, os.R_OK | os.W_OK)]
    if missing:
        return result("interfaces", False, devices=devices, unavailable=missing)
    if shutil.which("fuser"):
        busy = [name for name, path in (("lidar", LIDAR), ("xgo", XGO))
                if subprocess.run(["fuser", "-s", str(path)], check=False).returncode == 0]
        if busy:
            return result("interfaces", False, devices=devices, busy=busy)
    try:
        sys.path.insert(0, str(SDK))
        import ydlidar  # noqa: F401 - validates the installed Luwu SDK
        import xgolib  # noqa: F401 - import alone does not construct XGO
        sys.path.insert(0, str(BREEZY))
        from breezyslam.algorithms import RMHC_SLAM  # noqa: F401
    except (ImportError, OSError) as exc:
        return result("dependencies", False, error=f"{type(exc).__name__}: {exc}", breezy_path=str(BREEZY))
    return result("interfaces_and_dependencies", True, devices=devices, breezy_path=str(BREEZY))


def run_lidar() -> dict[str, Any]:
    cmd = [sys.executable, str(ROOT / "scripts/read_robotdog_lidar.py"),
           "--duration", "3", "--aggregate"]
    completed = subprocess.run(cmd, text=True, capture_output=True, timeout=18)
    if completed.returncode:
        return result("lidar_scan", False, error=completed.stderr.strip()[-500:] or completed.stdout.strip()[-500:])
    data = next((json.loads(line) for line in reversed(completed.stdout.splitlines())
                 if line.lstrip().startswith("{")), {})
    frames = int(data.get("frame_count", 0))
    counts = data.get("valid_point_count_min_median_max", [])
    median_points = float(counts[1]) if len(counts) == 3 else 0
    ok = frames >= 5 and median_points >= 150
    return result("lidar_scan", ok, frames=frames, median_valid_points=median_points,
                  scan_hz=data.get("scan_frequency_hz_min_median_max", []))


def odom_command(continuous: bool) -> list[str]:
    cmd = [sys.executable, "-u", str(ROOT / "scripts/run_robotdog_odometry.py")]
    return cmd + (["--continuous"] if continuous else ["--duration", "4"])


def odom_env() -> dict[str, str]:
    env = os.environ.copy()
    env["PYTHONPATH"] = str(BREEZY) + os.pathsep + env.get("PYTHONPATH", "")
    return env


def valid_pose(frame: dict[str, Any]) -> bool:
    try:
        return (int(frame["valid_points"]) >= 150 and int(frame["valid_bins"]) >= 100
                and all(math.isfinite(float(frame[key])) for key in ("x_m", "y_m", "yaw_deg")))
    except (KeyError, TypeError, ValueError):
        return False


def run_odometry() -> dict[str, Any]:
    completed = subprocess.run(odom_command(False), env=odom_env(), text=True,
                               capture_output=True, timeout=20)
    frames = []
    for line in completed.stdout.splitlines():
        if line.startswith(PREFIX):
            record = json.loads(line[len(PREFIX):])
            if record.get("event") == "frame":
                frames.append(record)
    good = sum(valid_pose(frame) for frame in frames)
    return result("lidar_odometry", completed.returncode == 0 and len(frames) >= 5 and good >= 5,
                  frames=len(frames), valid_frames=good,
                  error=completed.stderr.strip()[-500:] if completed.returncode else "")


class OdomStream:
    def __init__(self) -> None:
        self.process: subprocess.Popen[str] | None = None
        self.frames: list[tuple[float, dict[str, Any]]] = []
        self.error = ""
        self.condition = threading.Condition()
        self.thread: threading.Thread | None = None

    def __enter__(self) -> "OdomStream":
        self.process = subprocess.Popen(odom_command(True), env=odom_env(),
                                        text=True, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, bufsize=1)
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()
        return self

    def _read(self) -> None:
        assert self.process is not None and self.process.stdout is not None
        for line in self.process.stdout:
            if line.startswith(PREFIX):
                try:
                    record = json.loads(line[len(PREFIX):])
                except json.JSONDecodeError:
                    continue
                if record.get("event") == "frame":
                    with self.condition:
                        self.frames.append((time.monotonic(), record))
                        self.condition.notify_all()
            elif line.strip():
                self.error = line.strip()[-500:]
        with self.condition:
            self.condition.notify_all()

    def fresh(self, min_count: int, timeout: float = 8.0) -> tuple[int, dict[str, Any]]:
        deadline = time.monotonic() + timeout
        with self.condition:
            while len(self.frames) < min_count:
                if self.process is not None and self.process.poll() is not None:
                    raise RuntimeError(f"odometry reader exited: {self.error}")
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f"odometry produced only {len(self.frames)} frames: {self.error}")
                self.condition.wait(min(remaining, 0.25))
            age, frame = self.frames[-1]
            if time.monotonic() - age > 0.8 or not valid_pose(frame):
                raise RuntimeError("odometry pose is stale or invalid")
            return len(self.frames), frame

    def __exit__(self, _type: Any, _value: Any, _traceback: Any) -> None:
        if self.process is None:
            return
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        if self.thread is not None:
            self.thread.join(timeout=3)
        if self.process.stdout is not None:
            self.process.stdout.close()


def angle_change(a: float, b: float) -> float:
    return (b - a + 180) % 360 - 180


def run_motion() -> list[dict[str, Any]]:
    if not sys.stdin.isatty():
        return [result("motion", False, error="interactive terminal required for motion confirmation")]
    print("\n运动检查会先让 XGO 复位，然后前进约 0.7 秒并原地左转约 0.7 秒。")
    print("请确认周围至少 1 米净空、机器狗姿态稳定、有人守在旁边并已准备人工停止。")
    if input("确认后输入 MOVE 继续（其他输入取消）：").strip() != "MOVE":
        return [result("motion", False, error="operator cancelled motion check")]

    from xgolib import XGO as XGODriver
    checks = []
    with OdomStream() as odom:
        first_count, before = odom.fresh(5)
        dog = None
        try:
            dog = XGODriver(port=str(XGO))  # constructor sends reset/action 255
            time.sleep(1.0)
            odom.fresh(first_count + 2)
            _, before = odom.fresh(first_count + 2)
            dog.move_x(10, runtime=0.7)
            dog.stop()
            time.sleep(0.6)
            count, after_forward = odom.fresh(first_count + 5)
            time.sleep(0.5)
            count, forward_still = odom.fresh(count + 2)
            distance = math.hypot(float(after_forward["x_m"]) - float(before["x_m"]),
                                  float(after_forward["y_m"]) - float(before["y_m"]))
            stop_drift = math.hypot(float(forward_still["x_m"]) - float(after_forward["x_m"]),
                                   float(forward_still["y_m"]) - float(after_forward["y_m"]))
            checks.append(result("forward_and_stop", 0.02 <= distance <= 0.30 and stop_drift <= 0.03,
                                 measured_m=round(distance, 3), post_stop_drift_m=round(stop_drift, 3),
                                 command="move_x(10, runtime=0.7); stop"))
            if not checks[-1]["ok"]:
                return checks
            dog.turn(10, runtime=0.7)
            dog.stop()
            time.sleep(0.6)
            _, after_turn = odom.fresh(count + 3)
            time.sleep(0.5)
            _, turn_still = odom.fresh(count + 5)
            yaw = angle_change(float(forward_still["yaw_deg"]), float(after_turn["yaw_deg"]))
            stop_yaw_drift = angle_change(float(after_turn["yaw_deg"]), float(turn_still["yaw_deg"]))
            checks.append(result("turn_and_stop", 3 <= abs(yaw) <= 35 and abs(stop_yaw_drift) <= 4,
                                 measured_yaw_deg=round(yaw, 2), post_stop_drift_deg=round(stop_yaw_drift, 2),
                                 command="turn(10, runtime=0.7); stop"))
        finally:
            if dog is not None:
                try:
                    dog.stop()
                finally:
                    serial = getattr(dog, "ser", None)
                    if serial is not None and getattr(serial, "is_open", False):
                        serial.close()
    return checks


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--motion", action="store_true", help="also run short supervised forward/turn probes")
    args = parser.parse_args()
    checks = []
    try:
        checks.append(preflight())
        if checks[-1]["ok"]:
            checks.append(run_lidar())
        if checks[-1]["ok"]:
            checks.append(run_odometry())
        if checks[-1]["ok"] and args.motion:
            checks.extend(run_motion())
    except (Exception, KeyboardInterrupt) as exc:
        checks.append(result("interrupted_or_error", False, error=f"{type(exc).__name__}: {exc}"))
    print("\nSUMMARY " + json.dumps({"passed": all(c["ok"] for c in checks),
                                    "motion_requested": args.motion,
                                    "checks": checks}, ensure_ascii=False), flush=True)
    return 0 if all(c["ok"] for c in checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
