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
ODOM_SCRIPT = ROOT / "scripts/run_robotdog_odometry.py"
BREEZY_PATH = os.environ.get(
    "ROBOTDOG_BREEZY_PYTHON", str(ROOT / "third_party/BreezySLAM/python")
)
PORT = 8765
PREFIX = "@@ODOM@@"
MAX_MOTION_DURATION = 0.35
# Scan delivery has shown occasional 0.35–0.40 s gaps on the Pi. Keep a
# bounded lease long enough for normal jitter, but stop on a sustained gap.
CONTINUOUS_TTL = 0.80
MIN_VALID_POINTS = 150
MIN_VALID_BINS = 100
TELEMETRY_PATH = Path("/tmp/robotdog-nav-telemetry.jsonl")

lock = threading.RLock()
motion_lock = threading.Lock()
events: deque[dict[str, Any]] = deque(maxlen=300)
subscribers: set[queue.Queue[dict[str, Any]]] = set()
odom_state = "idle"
odom_session_id = 0
odom_process: subprocess.Popen[str] | None = None
odom_thread: threading.Thread | None = None
odom_stop = threading.Event()
latest_odom: dict[str, Any] | None = None
latest_odom_received_at = 0.0
latest_odom_quality_ok = False
latest_odom_quality_reason = "waiting for first LiDAR frame"
dog_connection: Any = None
host_adapter: Any = None
lidar_adapter: Any = None
xgo_adapter: Any = None
host_connected = False
host_health: dict[str, Any] = {}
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
            "lidar_session_id": odom_session_id,
            "pose": latest_odom,
            "pose_quality_ok": latest_odom_quality_ok,
            "pose_quality_reason": latest_odom_quality_reason,
            "host_connected": host_connected,
            "host_health": host_health,
            "robot_connected": dog_connection is not None,
            "robot_armed": robot_armed,
            "control_mode": "continuous" if continuous_deadline is not None else "stopped",
        }


class LocalHostAdapter:
    """Check only local service/device availability; deliberately never opens XGO."""

    def check(self) -> dict[str, Any]:
        lidar = Path(os.environ.get("ROBOTDOG_LIDAR_DEVICE", "/dev/ttyUSB0"))
        xgo = Path(os.environ.get("ROBOTDOG_XGO_DEVICE", "/dev/ttyAMA0"))
        return {"service": "ok", "lidar_device": "available" if os.access(lidar, os.R_OK | os.W_OK) else "unavailable",
                "xgo_device": "available" if xgo.exists() and os.access(xgo, os.R_OK | os.W_OK) else "unavailable"}


class LocalLidarAdapter:
    """Run the existing pose reader as a local child process."""

    def start(self, on_record: Any, on_exit: Any) -> subprocess.Popen[bytes]:
        env = os.environ.copy()
        env["PYTHONPATH"] = BREEZY_PATH + os.pathsep + env.get("PYTHONPATH", "")
        return subprocess.Popen([sys.executable, "-u", str(ODOM_SCRIPT), "--continuous"],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                env=env, start_new_session=True)


class LocalXGOAdapter:
    """Explicitly construct XGO only when the arm endpoint is requested."""

    def connect(self) -> Any:
        from xgolib import XGO
        return LocalXGOConnection(XGO(port=os.environ.get("ROBOTDOG_XGO_DEVICE", "/dev/ttyAMA0")))


class LocalXGOConnection:
    """Preserve the web API command JSON while mapping it to Pi-local xgolib."""

    def __init__(self, dog: Any):
        self.dog = dog

    def send(self, command: dict[str, Any]) -> dict[str, Any]:
        kind = command.get("command")
        if kind == "stop":
            self.dog.stop()
        elif kind == "velocity":
            axis, speed, duration = command["axis"], float(command["speed"]), float(command["duration"])
            limits = {"x": 25.0, "y": 18.0, "yaw": 100.0}
            if axis not in limits or abs(speed) > limits[axis] or not 0.05 <= duration <= 3.0:
                raise ValueError("velocity or duration is outside the XGO limits")
            {"x": self.dog.move_x, "y": self.dog.move_y, "yaw": self.dog.turn}[axis](speed, runtime=duration)
        elif kind == "continuous":
            vx, vy, vyaw = float(command["vx"]), float(command["vy"]), float(command["vyaw"])
            if max(abs(vx), abs(vy), abs(vyaw)) > 10:
                raise ValueError("continuous target outside conservative limits")
            self.dog.move_x(vx); self.dog.move_y(vy); self.dog.turn(vyaw)
        else:
            raise ValueError("unsupported XGO command")
        return {"ok": True}

    def close(self) -> None:
        try:
            self.dog.stop()
        finally:
            serial = getattr(self.dog, "ser", None)
            if serial is not None and getattr(serial, "is_open", False):
                serial.close()


host_adapter = host_adapter or LocalHostAdapter()
lidar_adapter = lidar_adapter or LocalLidarAdapter()
xgo_adapter = xgo_adapter or LocalXGOAdapter()


def connect_host() -> dict[str, Any]:
    global host_connected, host_health
    try:
        health = host_adapter.check()
        if any(value != "available" for key, value in health.items() if key.endswith("_device")):
            raise RuntimeError("one or more local device interfaces are unavailable")
        with lock:
            host_health = {**health, "state": "healthy", "error": ""}
            host_connected = True
    except Exception as exc:
        with lock:
            host_connected = False
            host_health = {"state": "error", "error": str(exc)}
        publish({"type": "status", "status": status()})
        raise RuntimeError(str(exc)) from exc
    publish({"type": "status", "status": status()})
    return {"connected": True, "health": host_health}


def disconnect_host() -> dict[str, Any]:
    global host_connected, host_health, robot_armed, dog_connection
    global continuous_deadline, continuous_target
    errors: list[str] = []
    try:
        stop_lidar()
    except Exception as exc:
        errors.append(f"LiDAR cleanup: {exc}")
    try:
        stop_robot(disconnect=True)
    except Exception as exc:
        errors.append(f"XGO cleanup: {exc}")
    finally:
        with motion_lock:
            robot_armed = False
            dog_connection = None
            continuous_deadline = None
            continuous_target = (0.0, 0.0)
        with lock:
            host_connected = False
            host_health = {"state": "error", "error": "; ".join(errors)} if errors else {
                "state": "disconnected", "error": ""}
        publish({"type": "status", "status": status()})
    if errors:
        raise RuntimeError("; ".join(errors))
    return {"connected": False, "lidar": odom_state, "robot": {"stopped": True, "connected": False}}


def lidar_worker(initial_process: Any = None, session_id: int = 0) -> None:
    global odom_process, odom_state, latest_odom, latest_odom_received_at
    global latest_odom_quality_ok, latest_odom_quality_reason
    process = initial_process
    failed = False
    try:
        assert process is not None and process.stdout is not None
        buffer = bytearray()
        while not odom_stop.is_set():
            if process.poll() is not None:
                raise RuntimeError(f"LiDAR process exited with status {process.poll()}")
            if hasattr(process.stdout, "fileno"):
                ready, _, _ = select.select([process.stdout.fileno()], [], [], 0.5)
                if not ready:
                    continue
                chunk = os.read(process.stdout.fileno(), 4096)
            else:
                chunk = process.stdout.read(4096)
            if not chunk:
                if process.poll() is not None:
                    raise RuntimeError(f"LiDAR process exited with status {process.poll()}")
                continue
            buffer.extend(chunk)
            while b"\n" in buffer:
                raw, _, remainder = buffer.partition(b"\n")
                buffer = bytearray(remainder)
                line = raw.decode("utf-8", errors="replace")
                if not line.startswith(PREFIX):
                    if line.strip():
                        publish({"type": "log", "message": line.strip()[-240:]})
                    continue
                try:
                    record = json.loads(line[len(PREFIX):])
                except json.JSONDecodeError:
                    continue
                if record.get("event") == "frame":
                    last_frame_at = time.monotonic()
                    quality_reasons: list[str] = []
                    if int(record.get("valid_points", 0)) < MIN_VALID_POINTS:
                        quality_reasons.append("too few valid LiDAR points")
                    if int(record.get("valid_bins", 0)) < MIN_VALID_BINS:
                        quality_reasons.append("too few valid LiDAR bins")
                    telemetry("odometry", index=record.get("index"), x_m=record.get("x_m"),
                              y_m=record.get("y_m"), yaw_deg=record.get("yaw_deg"),
                              valid_points=record.get("valid_points"), valid_bins=record.get("valid_bins"),
                              scan_frequency_hz=record.get("scan_frequency_hz"))
                    with lock:
                        previous = latest_odom
                        previous_at = latest_odom_received_at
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
                    publish({"type": "pose", "pose": record, "session_id": session_id})
                elif record.get("event") == "done":
                    publish({"type": "reader_done", "frames": record.get("frame_count")})
    except Exception as exc:
        if not odom_stop.is_set():
            failed = True
            latest_odom_quality_reason = str(exc)
            publish({"type": "error", "message": f"LiDAR reader: {type(exc).__name__}: {exc}", "session_id": session_id})
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill(); process.wait()
        if process is not None and getattr(process, "stdout", None) is not None:
            process.stdout.close()
        with lock:
            odom_process = None
            odom_state = "error" if failed else "idle"
        publish({"type": "status", "status": status()})


def stop_lidar() -> None:
    global odom_state, odom_process
    with lock:
        process = odom_process
        running = odom_thread is not None and odom_thread.is_alive()
        if running:
            odom_stop.set()
            odom_state = "stopping"
            telemetry("lidar_stop")
    if process is not None and process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        stdout = getattr(process, "stdout", None)
        if stdout is not None:
            stdout.close()
        with lock:
            odom_process = None
            odom_state = "idle"
        publish({"type": "status", "status": status()})
    thread = odom_thread
    if thread is not None and thread is not threading.current_thread():
        thread.join(timeout=3)
    with lock:
        if odom_state == "stopping":
            odom_state = "idle"
    if running:
        publish({"type": "status", "status": status()})


def start_lidar() -> int:
    global odom_thread, odom_state, latest_odom, latest_odom_received_at
    global latest_odom_quality_ok, latest_odom_quality_reason, odom_process, odom_thread, odom_session_id
    if not host_connected:
        raise RuntimeError("connect to the host and confirm local device health first")
    with lock:
        if not host_connected:
            raise RuntimeError("connect to the host and confirm local device health first")
        if odom_thread is not None and odom_thread.is_alive():
            raise RuntimeError("LiDAR stream already running")
        if odom_state not in {"idle", "error"}:
            raise RuntimeError(f"LiDAR cannot start while {odom_state}")
        odom_session_id += 1
        session_id = odom_session_id
        odom_thread = None
        odom_stop.clear()
        latest_odom = None
        latest_odom_received_at = 0.0
        latest_odom_quality_ok = False
        latest_odom_quality_reason = "waiting for first LiDAR frame"
        odom_state = "starting"
        try:
            process = lidar_adapter.start(None, None)
        except Exception as exc:
            odom_state = "error"
            latest_odom_quality_reason = str(exc)
            publish({"type": "error", "message": f"LiDAR start failed: {exc}", "session_id": session_id})
            raise RuntimeError(f"LiDAR start failed: {exc}") from exc
        odom_process = process
        odom_state = "running"
        publish({"type": "status", "status": status()})
        odom_thread = threading.Thread(target=lidar_worker, args=(process, session_id), daemon=True)
        odom_thread.start()
        return session_id


def connect_robot(confirmed: bool) -> dict[str, Any]:
    global dog_connection, robot_armed
    if not confirmed:
        raise ValueError("operator confirmation is required")
    with motion_lock:
        if dog_connection is None:
            dog_connection = xgo_adapter.connect()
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
        if not getattr(self.server, "auth_enabled", False):
            return True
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
        if self.path in {"/curve_controller.js", "/grid_nav.js", "/pose_anchor.js"}:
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
                session_id = start_lidar()
                self.send_json({"started": True, "session_id": session_id})
            elif self.path == "/api/lidar/stop":
                stop_lidar()
                self.send_json({"stopped": True, "message": "Local LiDAR reader stopped and resources released."})
            elif self.path == "/api/robot/connect":
                self.send_json(connect_robot(bool(payload.get("confirmed"))))
            elif self.path == "/api/host/connect":
                self.send_json(connect_host())
            elif self.path == "/api/host/disconnect":
                self.send_json(disconnect_host())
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
    global dog_connection, robot_armed
    connection = dog_connection
    dog_connection = None
    robot_armed = False
    if connection is not None:
        try:
            connection.close()
        except Exception as exc:
            print(f"[nav-web] close robot: {exc}", file=sys.stderr)


def make_server(bind: str, port: int, username: str, password: str) -> ThreadingHTTPServer:
    if bool(username) != bool(password):
        raise ValueError("ROBOTDOG_NAV_USERNAME and ROBOTDOG_NAV_PASSWORD must both be set or both be empty")
    try:
        address = ipaddress.ip_address(bind.split("%", 1)[0])
    except ValueError as exc:
        raise ValueError("ROBOTDOG_NAV_BIND must be a private or loopback IP address") from exc
    if address.is_unspecified or not (address.is_private or address.is_loopback or address.is_link_local):
        raise ValueError("ROBOTDOG_NAV_BIND must be a private or loopback IP address, not a wildcard/public address")
    server = ThreadingHTTPServer((bind, port), Handler)
    server.auth_username = username
    server.auth_password = password
    server.auth_enabled = bool(username and password)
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
    auth_status = "enabled" if server.auth_enabled else "disabled"
    print(f"HTTP Basic authentication {auth_status}; hardware starts only through panel actions.")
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
