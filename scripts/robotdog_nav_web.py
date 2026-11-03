#!/usr/bin/env python3
"""Local browser map/planner and supervised robotdog navigation demo."""

from __future__ import annotations

import json
import os
import queue
import select
import shlex
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
PAGE = ROOT / "web/robotdog_nav/index.html"
SAMPLE_MAP = ROOT / "web/robotdog_nav/maps/sample-3x3-one-obstacle.json"
SSH_CONFIG = ROOT / "robotdog.ssh.conf"
ODOM_SCRIPT = ROOT / "scripts/run_robotdog_odometry.py"
BREEZY_PATH = "/home/pi/robotdog-breezyslam/python"
HOST = "robotdog"
PORT = 8765
PREFIX = "@@ODOM@@"
MAX_MOTION_DURATION = 0.35
TELEMETRY_PATH = Path("/tmp/robotdog-nav-telemetry.jsonl")
LIDAR_START_TIMEOUT = 12.0
LIDAR_FRAME_TIMEOUT = 2.5
LIDAR_MAX_ATTEMPTS = 3

lock = threading.RLock()
motion_lock = threading.Lock()
events: deque[dict[str, Any]] = deque(maxlen=300)
subscribers: set[queue.Queue[dict[str, Any]]] = set()
odom_state = "idle"
odom_process: subprocess.Popen[str] | None = None
odom_thread: threading.Thread | None = None
odom_stop = threading.Event()
latest_odom: dict[str, Any] | None = None
dog_connection: Any = None
robot_armed = False


def telemetry(event: str, **fields: Any) -> None:
    record = {"t": time.time(), "event": event, **fields}
    try:
        with TELEMETRY_PATH.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, ensure_ascii=False) + "\n")
    except OSError:
        pass


def publish(event: dict[str, Any]) -> None:
    with lock:
        events.append(event)
        targets = list(subscribers)
    for target in targets:
        try:
            target.put_nowait(event)
        except queue.Full:
            try:
                target.get_nowait()
                target.put_nowait(event)
            except (queue.Empty, queue.Full):
                pass


def status() -> dict[str, Any]:
    with lock:
        return {
            "lidar": odom_state,
            "pose": latest_odom,
            "robot_connected": dog_connection is not None,
            "robot_armed": robot_armed,
        }


def lidar_worker() -> None:
    global odom_process, odom_state, latest_odom
    command = (
        f"PYTHONPATH={BREEZY_PATH} "
        "python3 -u - --duration 120"
    )
    with lock:
        odom_state = "starting"
    publish({"type": "status", "status": status()})
    try:
        for attempt in range(1, LIDAR_MAX_ATTEMPTS + 1):
            if odom_stop.is_set():
                break
            process: subprocess.Popen[str] | None = None
            frame_count = 0
            last_frame_at = time.monotonic()
            try:
                with ODOM_SCRIPT.open("rb") as source:
                    process = subprocess.Popen(
                        ["ssh", "-T", "-o", "ConnectTimeout=5", "-F", str(SSH_CONFIG), HOST, command],
                        stdin=source,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT,
                        text=True,
                        bufsize=1,
                        start_new_session=True,
                    )
                with lock:
                    odom_process = process
                    odom_state = "running"
                publish({"type": "status", "status": status()})
                assert process.stdout is not None
                while True:
                    if odom_stop.is_set():
                        break
                    ready, _, _ = select.select([process.stdout], [], [], 0.5)
                    if not ready:
                        if time.monotonic() - last_frame_at > (LIDAR_FRAME_TIMEOUT if frame_count else LIDAR_START_TIMEOUT):
                            publish({"type": "log", "message": "LiDAR 会话超时，正在重启读取会话。"})
                            break
                        if process.poll() is not None:
                            break
                        continue
                    line = process.stdout.readline()
                    if not line:
                        break
                    if line.startswith(PREFIX):
                        try:
                            record = json.loads(line[len(PREFIX):])
                        except json.JSONDecodeError:
                            continue
                        if record.get("event") == "frame":
                            frame_count += 1
                            last_frame_at = time.monotonic()
                            telemetry("odometry", index=record.get("index"), x_m=record.get("x_m"),
                                      y_m=record.get("y_m"), yaw_deg=record.get("yaw_deg"),
                                      valid_points=record.get("valid_points"),
                                      valid_bins=record.get("valid_bins"),
                                      scan_frequency_hz=record.get("scan_frequency_hz"))
                            with lock:
                                latest_odom = record
                            publish({"type": "pose", "pose": record})
                        elif record.get("event") == "done":
                            publish({"type": "reader_done", "frames": record.get("frame_count")})
                    else:
                        clean = line.strip()
                        if clean:
                            publish({"type": "log", "message": clean[-240:]})
                code = process.poll()
                if code is None:
                    try:
                        os.killpg(process.pid, 15)
                    except ProcessLookupError:
                        pass
                    code = process.wait(timeout=3)
                if frame_count and code == 0:
                    break
                if attempt < LIDAR_MAX_ATTEMPTS and not odom_stop.is_set():
                    publish({"type": "log", "message": f"LiDAR 会话第 {attempt} 次结束，{attempt + 1}/{LIDAR_MAX_ATTEMPTS} 次重试。"})
                    time.sleep(1.0)
            finally:
                if process is not None and process.poll() is None:
                    try:
                        os.killpg(process.pid, 15)
                    except ProcessLookupError:
                        pass
                    try:
                        process.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        try:
                            os.killpg(process.pid, 9)
                        except ProcessLookupError:
                            pass
                with lock:
                    odom_process = None
        if not odom_stop.is_set() and attempt >= LIDAR_MAX_ATTEMPTS:
            publish({"type": "error", "message": "LiDAR 连续会话失败；请检查雷达状态后重试。"})
    except Exception as exc:
        publish({"type": "error", "message": f"LiDAR reader: {type(exc).__name__}: {exc}"})
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        with lock:
            odom_process = None
            odom_state = "idle"
        publish({"type": "status", "status": status()})


def stop_lidar() -> None:
    global odom_state
    with lock:
        process = odom_process
        running = odom_thread is not None and odom_thread.is_alive()
        if running:
            odom_stop.set()
            odom_state = "stopping"
            telemetry("lidar_stop")
    if process is not None and process.poll() is None:
        process.terminate()
    if running:
        publish({"type": "status", "status": status()})


def connect_robot(confirmed: bool) -> dict[str, Any]:
    global dog_connection, robot_armed
    if not confirmed:
        raise ValueError("operator confirmation is required")
    with motion_lock:
        if dog_connection is None:
            sys.path.insert(0, str(ROOT / "scripts"))
            from robotdog_repl import RobotDogConnection

            dog_connection = RobotDogConnection(SSH_CONFIG, HOST)
        robot_armed = True
    publish({"type": "status", "status": status()})
    return {"connected": True, "armed": True,
            "notice": "XGO connected. Its constructor sends reset/action 255."}


def stop_robot(disconnect: bool = False) -> dict[str, Any]:
    global dog_connection, robot_armed
    with motion_lock:
        connection = dog_connection
        robot_armed = False
        if connection is not None:
            try:
                connection.send({"command": "stop"})
            finally:
                if disconnect:
                    connection.close()
                    dog_connection = None
    publish({"type": "status", "status": status()})
    return {"stopped": True, "connected": dog_connection is not None}


def send_motion(axis: str, speed: float, duration: float) -> dict[str, Any]:
    if axis not in {"x", "yaw"}:
        raise ValueError("only forward/backward and yaw commands are enabled")
    if abs(speed) > 10 or speed == 0:
        raise ValueError("motion speed magnitude must be 1..10")
    if not 0.05 <= duration <= MAX_MOTION_DURATION:
        raise ValueError(f"motion duration must be 0.05..{MAX_MOTION_DURATION:.2f}s")
    with motion_lock:
        if not robot_armed or dog_connection is None:
            raise RuntimeError("robot is not armed")
        telemetry("motion_command", axis=axis, speed=speed, duration=duration)
        response = dog_connection.send({
            "command": "velocity", "axis": axis,
            "speed": speed, "duration": duration,
        })
    if not response.get("ok"):
        telemetry("motion_result", ok=False, axis=axis, speed=speed, duration=duration,
                  message=response.get("message", "XGO command failed"))
        raise RuntimeError(str(response.get("message", "XGO command failed")))
    telemetry("motion_result", ok=True, axis=axis, speed=speed, duration=duration)
    return {"sent": True, "axis": axis, "speed": speed, "duration": duration}


class Handler(BaseHTTPRequestHandler):
    server_version = "RobotDogNav/0.1"

    def handle(self) -> None:
        try:
            super().handle()
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, fmt: str, *args: object) -> None:
        sys.stderr.write("[nav-web] " + fmt % args + "\n")

    def send_json(self, data: dict[str, Any], code: int = 200) -> None:
        body = json.dumps(data, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def read_json(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0"))
        if length > 32_000:
            raise ValueError("request too large")
        return json.loads(self.rfile.read(length) or b"{}")

    def do_GET(self) -> None:
        if self.path == "/":
            data = PAGE.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif self.path == "/maps/sample-3x3-one-obstacle.json":
            data = SAMPLE_MAP.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
        elif self.path == "/api/status":
            self.send_json(status())
        elif self.path == "/api/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            channel: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=100)
            with lock:
                subscribers.add(channel)
            try:
                self.wfile.write(("data:" + json.dumps({"type": "status", "status": status()}) + "\n\n").encode())
                self.wfile.flush()
                while True:
                    try:
                        event = channel.get(timeout=12)
                        payload = json.dumps(event, ensure_ascii=False)
                        self.wfile.write(f"data:{payload}\n\n".encode())
                    except queue.Empty:
                        self.wfile.write(b":keepalive\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                with lock:
                    subscribers.discard(channel)
        else:
            self.send_error(404)

    def do_POST(self) -> None:
        try:
            payload = self.read_json()
            if self.path == "/api/lidar/start":
                global odom_thread
                with lock:
                    if odom_thread is not None and odom_thread.is_alive():
                        raise RuntimeError("LiDAR stream already running")
                    odom_stop.clear()
                    odom_thread = threading.Thread(target=lidar_worker, daemon=True)
                    odom_thread.start()
                self.send_json({"started": True})
            elif self.path == "/api/lidar/stop":
                stop_lidar()
                self.send_json({"stopping": True, "message": "LiDAR reader is closing; the bounded run may take a moment to stop."})
            elif self.path == "/api/robot/connect":
                self.send_json(connect_robot(bool(payload.get("confirmed"))))
            elif self.path == "/api/robot/stop":
                self.send_json(stop_robot())
            elif self.path == "/api/robot/disconnect":
                self.send_json(stop_robot(disconnect=True))
            elif self.path == "/api/motion":
                telemetry("motion_context", context=payload.get("context", {}))
                self.send_json(send_motion(str(payload.get("axis", "")),
                                           float(payload.get("speed", 0)),
                                           float(payload.get("duration", 0))))
            else:
                self.send_error(404)
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self.send_json({"error": str(exc)}, 400)
        except Exception as exc:
            self.send_json({"error": str(exc)}, 409)


def close_robot() -> None:
    global dog_connection
    connection = dog_connection
    dog_connection = None
    if connection is not None:
        try:
            connection.close()
        except Exception as exc:
            print(f"[nav-web] close robot: {exc}", file=sys.stderr)


def main() -> None:
    import atexit

    atexit.register(close_robot)
    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    server.daemon_threads = True
    print(f"Robotdog navigation UI: http://127.0.0.1:{PORT}")
    print("Loopback only. No hardware starts until you click Connect/arm or Start LiDAR.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop_lidar()
        close_robot()
        server.server_close()


if __name__ == "__main__":
    main()
