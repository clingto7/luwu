#!/usr/bin/env python3
"""Local browser map/planner and supervised robotdog navigation demo."""

from __future__ import annotations

import base64
import hmac
import ipaddress
import json
import math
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
# Scan delivery has shown occasional 0.35–0.40 s gaps on the Pi. Keep a
# bounded lease long enough for normal jitter, but stop on a sustained gap.
CONTINUOUS_TTL = 0.80
MIN_VALID_POINTS = 150
MIN_VALID_BINS = 100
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
remote_odom_pid: int | None = None
latest_odom: dict[str, Any] | None = None
latest_odom_received_at = 0.0
latest_odom_quality_ok = False
latest_odom_quality_reason = "waiting for first LiDAR frame"
dog_connection: Any = None
robot_armed = False
continuous_deadline: float | None = None
continuous_target = (0.0, 0.0)
continuous_stop = threading.Event()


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
            "pose_quality_ok": latest_odom_quality_ok,
            "pose_quality_reason": latest_odom_quality_reason,
            "robot_connected": dog_connection is not None,
            "robot_armed": robot_armed,
            "control_mode": "continuous" if continuous_deadline is not None else "stopped",
        }


def terminate_remote_reader(pid: int) -> None:
    """Release the robot's LiDAR serial port after a local SSH disconnect."""
    try:
        result = subprocess.run(
            ["ssh", "-T", "-o", "ConnectTimeout=4", "-o", "ProxyCommand=none",
             "-o", "ProxyJump=none", "-F", str(SSH_CONFIG), HOST,
             f"kill -TERM {pid} 2>/dev/null || true"],
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, timeout=5, check=False,
        )
        telemetry("lidar_remote_cleanup", pid=pid, ssh_returncode=result.returncode)
    except (OSError, subprocess.TimeoutExpired) as exc:
        telemetry("lidar_remote_cleanup_failed", pid=pid, error=type(exc).__name__)


def lidar_worker() -> None:
    global odom_process, odom_state, latest_odom, latest_odom_received_at
    global latest_odom_quality_ok, latest_odom_quality_reason
    global remote_odom_pid
    command = (
        f"PYTHONPATH={BREEZY_PATH} "
        "python3 -u - --continuous"
    )
    with lock:
        odom_state = "starting"
    publish({"type": "status", "status": status()})
    try:
        for attempt in range(1, LIDAR_MAX_ATTEMPTS + 1):
            if odom_stop.is_set():
                break
            process: subprocess.Popen[bytes] | None = None
            frame_count = 0
            remote_pid: int | None = None
            reader_done = False
            last_frame_at = time.monotonic()
            try:
                with ODOM_SCRIPT.open("rb") as source:
                    process = subprocess.Popen(
                        ["ssh", "-T", "-o", "ConnectTimeout=5", "-o", "ProxyCommand=none",
                         "-o", "ProxyJump=none", "-F", str(SSH_CONFIG), HOST, command],
                        stdin=source,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT,
                        text=False,
                        bufsize=0,
                        start_new_session=True,
                    )
                with lock:
                    odom_process = process
                    odom_state = "running"
                publish({"type": "status", "status": status()})
                assert process.stdout is not None
                stdout_buffer = bytearray()
                while True:
                    if odom_stop.is_set():
                        break
                    ready, _, _ = select.select([process.stdout.fileno()], [], [], 0.5)
                    if not ready:
                        if time.monotonic() - last_frame_at > (LIDAR_FRAME_TIMEOUT if frame_count else LIDAR_START_TIMEOUT):
                            publish({"type": "log", "message": "LiDAR 会话超时，正在重启读取会话。"})
                            break
                        if process.poll() is not None:
                            break
                        continue
                    chunk = os.read(process.stdout.fileno(), 4096)
                    if not chunk:
                        break
                    stdout_buffer.extend(chunk)
                    while b"\n" in stdout_buffer:
                        raw_line, _, remainder = stdout_buffer.partition(b"\n")
                        stdout_buffer = bytearray(remainder)
                        line = raw_line.decode("utf-8", errors="replace")
                        if line.startswith(PREFIX):
                            try:
                                record = json.loads(line[len(PREFIX):])
                            except json.JSONDecodeError:
                                continue
                            if record.get("event") == "started":
                                try:
                                    remote_pid = int(record["pid"])
                                except (KeyError, TypeError, ValueError):
                                    remote_pid = None
                                with lock:
                                    remote_odom_pid = remote_pid
                                telemetry("lidar_remote_started", pid=remote_pid)
                            elif record.get("event") == "frame":
                                frame_count += 1
                                last_frame_at = time.monotonic()
                                quality_reasons: list[str] = []
                                if int(record.get("valid_points", 0)) < MIN_VALID_POINTS:
                                    quality_reasons.append("too few valid LiDAR points")
                                if int(record.get("valid_bins", 0)) < MIN_VALID_BINS:
                                    quality_reasons.append("too few valid LiDAR bins")
                                telemetry("odometry", index=record.get("index"), x_m=record.get("x_m"),
                                          y_m=record.get("y_m"), yaw_deg=record.get("yaw_deg"),
                                          valid_points=record.get("valid_points"),
                                          valid_bins=record.get("valid_bins"),
                                          scan_frequency_hz=record.get("scan_frequency_hz"))
                                with lock:
                                    previous = latest_odom
                                    previous_at = latest_odom_received_at
                                    # A user may reposition the dog by hand while
                                    # navigation is idle. Treat large pose deltas
                                    # as faults only while a motion lease is active.
                                    if (continuous_deadline is not None and previous and
                                            last_frame_at - previous_at <= CONTINUOUS_TTL):
                                        dx = float(record.get("x_m", 0)) - float(previous.get("x_m", 0))
                                        dy = float(record.get("y_m", 0)) - float(previous.get("y_m", 0))
                                        dh = (float(record.get("yaw_deg", 0)) - float(previous.get("yaw_deg", 0)) + 180) % 360 - 180
                                        if math.hypot(dx, dy) > 0.10 or abs(dh) > 15:
                                            quality_reasons.append("odometry jump exceeded per-frame limit")
                                    record["quality_ok"] = not quality_reasons
                                    record["quality_reason"] = "; ".join(quality_reasons)
                                    latest_odom = record
                                    latest_odom_received_at = time.monotonic()
                                    latest_odom_quality_ok = not quality_reasons
                                    latest_odom_quality_reason = record["quality_reason"] or "ok"
                                publish({"type": "pose", "pose": record})
                            elif record.get("event") == "done":
                                reader_done = True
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
                if code == 0:
                    reader_done = True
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
                if remote_pid is not None and not reader_done:
                    terminate_remote_reader(remote_pid)
                with lock:
                    odom_process = None
                    if remote_odom_pid == remote_pid:
                        remote_odom_pid = None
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
    global dog_connection, robot_armed, continuous_deadline, continuous_target
    with motion_lock:
        connection = dog_connection
        robot_armed = False
        continuous_deadline = None
        continuous_target = (0.0, 0.0)
        if connection is not None:
            try:
                connection.send({"command": "stop"})
            finally:
                if disconnect:
                    connection.close()
                    dog_connection = None
    publish({"type": "status", "status": status()})
    return {"stopped": True, "connected": dog_connection is not None}


def send_continuous(vx: float, yaw: float, ttl: float = CONTINUOUS_TTL) -> dict[str, Any]:
    """Renew a bounded XGO target; the independent watchdog stops on lease expiry."""
    global continuous_deadline, continuous_target
    if not all(map(math.isfinite, (vx, yaw, ttl))):
        raise ValueError("continuous target must be finite")
    if abs(vx) > 10 or abs(yaw) > 10 or not 0.05 <= ttl <= CONTINUOUS_TTL:
        raise ValueError("continuous target or lease exceeds field-trial bounds")
    with motion_lock:
        if not robot_armed or dog_connection is None:
            raise RuntimeError("robot is not armed")
        if odom_state != "running" or time.monotonic() - latest_odom_received_at > CONTINUOUS_TTL:
            raise RuntimeError("fresh LiDAR pose required for continuous motion")
        if not latest_odom_quality_ok:
            continuous_deadline = None
            dog_connection.send({"command": "stop"})
            raise RuntimeError("LiDAR pose rejected: " + latest_odom_quality_reason)
        if (vx, yaw) != continuous_target:
            response = dog_connection.send({"command": "continuous", "vx": vx, "vy": 0, "vyaw": yaw})
            if not response.get("ok"):
                continuous_deadline = None
                dog_connection.send({"command": "stop"})
                raise RuntimeError(str(response.get("message", "XGO continuous target failed")))
            continuous_target = (vx, yaw)
        continuous_deadline = time.monotonic() + ttl
        telemetry("continuous_target", vx=vx, yaw=yaw, ttl=ttl)
    return {"accepted": True, "vx": vx, "yaw": yaw, "ttl": ttl}


def continuous_watchdog() -> None:
    """Stop the dog even if browser updates cease while the server remains alive."""
    global continuous_deadline, continuous_target
    while not continuous_stop.wait(0.02):
        with motion_lock:
            if continuous_deadline is not None and time.monotonic() >= continuous_deadline:
                connection = dog_connection
                continuous_deadline = None
                continuous_target = (0.0, 0.0)
                if connection is not None:
                    try:
                        connection.send({"command": "stop"})
                        telemetry("continuous_expired_stop")
                    except Exception as exc:
                        telemetry("continuous_stop_error", message=str(exc))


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

    def parse_request(self) -> bool:
        if not super().parse_request():
            return False
        username = getattr(self.server, "auth_username", "")
        password = getattr(self.server, "auth_password", "")
        authorization = self.headers.get("Authorization", "")
        supplied_user = supplied_password = ""
        scheme, _, encoded = authorization.partition(" ")
        if scheme.lower() == "basic":
            try:
                decoded = base64.b64decode(encoded, validate=True).decode("utf-8")
                supplied_user, _, supplied_password = decoded.partition(":")
            except (ValueError, UnicodeDecodeError):
                pass
        if not (hmac.compare_digest(supplied_user, username) and
                hmac.compare_digest(supplied_password, password)):
            self.close_connection = True
            self.send_response(401)
            self.send_header("WWW-Authenticate", 'Basic realm="Robotdog navigation"')
            self.send_header("Content-Length", "0")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            return False
        return True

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
        if self.path in {"/curve_controller.js", "/grid_nav.js"}:
            data = (PAGE.parent / self.path[1:]).read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/javascript; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
        elif self.path == "/":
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
                global odom_thread, latest_odom, latest_odom_received_at
                global latest_odom_quality_ok, latest_odom_quality_reason
                with lock:
                    if odom_thread is not None and odom_thread.is_alive():
                        raise RuntimeError("LiDAR stream already running")
                    odom_stop.clear()
                    latest_odom = None
                    latest_odom_received_at = 0.0
                    latest_odom_quality_ok = False
                    latest_odom_quality_reason = "waiting for first LiDAR frame"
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
            elif self.path == "/api/continuous":
                self.send_json(send_continuous(float(payload.get("vx", 0)),
                                               float(payload.get("yaw", 0)),
                                               float(payload.get("ttl", CONTINUOUS_TTL))))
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


def make_server(bind: str, port: int, username: str, password: str) -> ThreadingHTTPServer:
    if not username or not password:
        raise ValueError("ROBOTDOG_NAV_USERNAME and ROBOTDOG_NAV_PASSWORD must be configured")
    try:
        address = ipaddress.ip_address(bind.split("%", 1)[0])
    except ValueError as exc:
        raise ValueError("ROBOTDOG_NAV_BIND must be a private or loopback IP address") from exc
    if address.is_unspecified or not (address.is_private or address.is_loopback or address.is_link_local):
        raise ValueError("ROBOTDOG_NAV_BIND must be a private or loopback IP address, not a wildcard/public address")
    server = ThreadingHTTPServer((bind, port), Handler)
    server.auth_username = username
    server.auth_password = password
    server.daemon_threads = True
    return server


def main() -> None:
    import atexit

    atexit.register(close_robot)
    watchdog = threading.Thread(target=continuous_watchdog, name="continuous-watchdog", daemon=True)
    watchdog.start()
    bind = os.environ.get("ROBOTDOG_NAV_BIND", "127.0.0.1")
    port = int(os.environ.get("ROBOTDOG_NAV_PORT", str(PORT)))
    server = make_server(bind, port, os.environ.get("ROBOTDOG_NAV_USERNAME", ""),
                         os.environ.get("ROBOTDOG_NAV_PASSWORD", ""))
    display_host = f"[{bind}]" if ":" in bind else bind
    print(f"Robotdog navigation UI: http://{display_host}:{port}")
    print("HTTP Basic authentication enabled; hardware starts only through panel actions.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        continuous_stop.set()
        stop_robot()
        stop_lidar()
        close_robot()
        server.server_close()


if __name__ == "__main__":
    main()
