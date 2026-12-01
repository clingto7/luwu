#!/usr/bin/env python3
"""Local interactive REPL that forwards XGO commands to the robot over SSH."""

from __future__ import annotations

import argparse
import base64
import json
import math
import shlex
import subprocess
from pathlib import Path


PREFIX = "@@ROBOTDOG@@"
DEFAULT_SSH_CONFIG = Path(__file__).resolve().parent.parent / "robotdog.ssh.conf"
MAX_DURATION_S = 3.0
VX_LIMIT, VY_LIMIT, VYAW_LIMIT = 25.0, 18.0, 100.0
ARM_X_LIMIT, ARM_Z_LIMIT = (-80.0, 155.0), (-95.0, 155.0)
ARM_THETA_LIMIT, ARM_RADIUS_LIMIT = (70.0, 270.0), (80.0, 140.0)

# Presets shown by the launcher's M-series group performance app.
PRESET_ACTIONS = {
    "lie": (1, "趴下"), "stand": (2, "站立"), "crouch": (6, "蹲起"),
    "roll": (7, "转动 Roll"), "pitch": (8, "转动 Pitch"),
    "yaw": (9, "转动 Yaw"), "rotate": (10, "三轴转动"),
    "pee": (11, "撒尿"), "sit": (12, "坐下"), "wave": (13, "招手"),
    "handshake": (19, "握手"), "look": (22, "张望"),
    "grab-high": (128, "上抓"), "grab-mid": (129, "中抓"),
    "grab-low": (130, "下抓"),
}

# This short-lived worker runs on the Raspberry Pi. Its stdin/stdout are the
# persistent SSH channel; the interactive prompt itself stays on this host.
REMOTE_WORKER = r'''import json, math, sys
PREFIX = "@@ROBOTDOG@@"
def emit(value):
    print(PREFIX + json.dumps(value, ensure_ascii=False), flush=True)
dog = None
perform_active = False
try:
    from xgolib import XGO
    dog = XGO(port="/dev/ttyAMA0")
    emit({"event": "ready", "firmware": getattr(dog, "version", "")})
    for line in sys.stdin:
        try:
            request = json.loads(line)
            command = request.get("command")
            if command == "shutdown":
                break
            if command == "velocity":
                axis, speed, duration = request["axis"], float(request["speed"]), float(request["duration"])
                limits = {"x": 25.0, "y": 18.0, "yaw": 100.0}
                if axis not in limits or not math.isfinite(speed) or not math.isfinite(duration) or abs(speed) > limits[axis] or not 0.05 <= duration <= 3.0:
                    raise ValueError("velocity or duration is outside the REPL limits")
                method = {"x": dog.move_x, "y": dog.move_y, "yaw": dog.turn}[axis]
                method(speed, runtime=duration)
                message = "velocity command finished; axis returned to zero"
            elif command == "continuous":
                # Persistent target update: unlike velocity/move, this does not
                # sleep or zero the axes. The caller must renew targets and
                # send stop on expiry/fault; worker shutdown also stops below.
                vx, vy, vyaw = (float(request[k]) for k in ("vx", "vy", "vyaw"))
                if not all(map(math.isfinite, (vx, vy, vyaw))) or abs(vx) > 10 or abs(vy) > 10 or abs(vyaw) > 10:
                    raise ValueError("continuous target outside conservative probe limits")
                dog.move_x(vx); dog.move_y(vy); dog.turn(vyaw)
                message = "continuous target updated; axes remain commanded until next update or stop"
            elif command == "move":
                vx, vy, vyaw = float(request["vx"]), float(request["vy"]), float(request["vyaw"])
                duration = float(request["duration"])
                if not all(map(math.isfinite, (vx, vy, vyaw, duration))) or abs(vx) > 25 or abs(vy) > 18 or abs(vyaw) > 100 or not 0.05 <= duration <= 3.0:
                    raise ValueError("velocity or duration is outside the REPL limits")
                try:
                    dog.move_x(vx); dog.move_y(vy); dog.turn(vyaw)
                    import time
                    time.sleep(duration)
                finally:
                    dog.stop()
                message = "combined move finished; all velocities returned to zero"
            elif command == "stop":
                dog.stop(); message = "velocity stop sent"
            elif command == "action":
                action_id = int(request["id"])
                if action_id not in (1, 2, 6, 7, 8, 9, 10, 11, 12, 13, 19, 22, 128, 129, 130):
                    raise ValueError("preset action is not in the M-series list")
                dog.action(action_id, wait=True); message = "preset action finished"
            elif command == "reset":
                dog.reset(); message = "reset/action 255 finished"
            elif command == "pace":
                mode = request["mode"]
                if mode not in ("slow", "normal", "high"): raise ValueError("invalid pace")
                dog.pace(mode); message = "pace set to " + mode
            elif command == "gait":
                mode = request["mode"]
                if mode not in ("walk", "trot", "high_walk", "slow_trot"): raise ValueError("invalid gait")
                dog.gait_type(mode); message = "gait set to " + mode
            elif command == "perform":
                perform_active = bool(request["enabled"])
                dog.perform(int(perform_active)); message = "performance mode " + ("on" if perform_active else "off")
            elif command == "arm":
                x, z = float(request["x"]), float(request["z"])
                if not -80 <= x <= 155 or not -95 <= z <= 155: raise ValueError("arm x/z outside xgolib limits")
                dog.arm(x, z); message = "arm Cartesian position sent"
            elif command == "arm-polar":
                theta, radius = float(request["theta"]), float(request["radius"])
                if not 70 <= theta <= 270 or not 80 <= radius <= 140: raise ValueError("arm polar position outside xgolib limits")
                dog.arm_polar(theta, radius); message = "arm polar position sent"
            elif command == "claw":
                position = int(request["position"])
                if not 0 <= position <= 255: raise ValueError("claw position must be 0..255")
                dog.claw(position); message = "claw position sent"
            elif command == "arm-speed":
                speed = int(request["speed"])
                if not 0 <= speed <= 255: raise ValueError("arm speed must be 0..255")
                dog.arm_speed(speed); message = "arm speed sent"
            elif command == "read":
                name = request["name"]
                readers = {"battery": dog.read_battery, "imu": dog.read_imu,
                           "yaw": dog.read_yaw, "roll": dog.read_roll, "pitch": dog.read_pitch,
                           "motors": dog.read_motor}
                if name not in readers: raise ValueError("unknown read command")
                message = repr(readers[name]())
            else:
                raise ValueError("unknown command")
            emit({"event": "result", "ok": True, "message": message})
        except Exception as exc:
            emit({"event": "result", "ok": False, "message": type(exc).__name__ + ": " + str(exc)})
finally:
    if dog is not None:
        try:
            if perform_active: dog.perform(0)
        finally:
            try:
                dog.stop()
            finally:
                if getattr(dog, "ser", None) is not None and dog.ser.is_open:
                    dog.ser.close()
    emit({"event": "closed"})
'''


def number(value: str, label: str) -> float:
    try:
        result = float(value)
    except ValueError as exc:
        raise ValueError(f"{label} must be a number") from exc
    if not math.isfinite(result):
        raise ValueError(f"{label} must be finite")
    return result


def require_range(value: float, low: float, high: float, label: str) -> None:
    if not low <= value <= high:
        raise ValueError(f"{label} must be in [{low:g}, {high:g}]")


class RobotDogConnection:
    def __init__(self, ssh_config: Path, host: str) -> None:
        payload = base64.b64encode(REMOTE_WORKER.encode("utf-8")).decode("ascii")
        remote_command = (
            "python3 -u -c 'import base64; exec(compile(base64.b64decode(\""
            + payload
            + "\"), \"<robotdog-worker>\", \"exec\"))'"
        )
        self.process = subprocess.Popen(
            ["ssh", "-T", "-o", "ConnectTimeout=5", "-F", str(ssh_config), host, remote_command],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        if self.process.stdin is None or self.process.stdout is None:
            raise RuntimeError("could not open SSH worker pipes")
        self.stdin = self.process.stdin
        self.stdout = self.process.stdout
        try:
            ready = self._receive_event()
        except Exception:
            self.close()
            raise
        if ready.get("event") != "ready":
            self.close()
            raise RuntimeError(f"robot worker failed to initialize: {ready}")
        print(f"Connected to robot over SSH (firmware {ready.get('firmware', '?')}).")

    def _receive_event(self) -> dict[str, object]:
        while True:
            line = self.stdout.readline()
            if line == "":
                code = self.process.poll()
                raise ConnectionError(f"SSH worker ended unexpectedly (exit {code})")
            line = line.rstrip("\n")
            if line.startswith(PREFIX):
                return json.loads(line[len(PREFIX):])
            if line:
                print(f"[robot] {line}")

    def send(self, request: dict[str, object]) -> dict[str, object]:
        self.stdin.write(json.dumps(request, ensure_ascii=False) + "\n")
        self.stdin.flush()
        return self._receive_event()

    def close(self) -> None:
        if self.process.poll() is None:
            try:
                self.stdin.write('{"command":"shutdown"}\n')
                self.stdin.flush()
                self.process.wait(timeout=15)
            except (BrokenPipeError, OSError, subprocess.TimeoutExpired):
                self.process.terminate()
                try:
                    self.process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
        self.stdin.close()
        self.stdout.close()


def print_actions() -> None:
    for name, (action_id, label) in PRESET_ACTIONS.items():
        print(f"  {name:<12} action {action_id:<3} {label}")


def help_text() -> str:
    return f"""Local REPL commands (each motion has a finite duration):
  forward <speed> <sec>       backward <speed> <sec>
  left <speed> <sec>           right <speed> <sec>
  turn+ <speed> <sec>          turn- <speed> <sec>
  move <vx> <vy> <yaw> <sec>   combine x/y/yaw velocities for one timed move
  stop                         zero translation and turn velocities
  action <preset-name>         run a named preset and wait for completion
  actions                      list preset names and IDs
  reset                        send action 255
  pace <slow|normal|high>      gait <walk|trot|high_walk|slow_trot>
  perform <on|off>             toggle repeating performance mode
  arm <x> <z>                  arm x {{-80..155}}, z {{-95..155}}
  arm-polar <theta> <radius>   theta {{70..270}}, radius {{80..140}}
  claw <open|close|0..255>     arm-speed <0..255>
  battery | imu | yaw | roll | pitch | motors
  help                         quit

Motion caps: |VX| <= {VX_LIMIT:g}, |VY| <= {VY_LIMIT:g},
|VYAW| <= {VYAW_LIMIT:g}, duration <= {MAX_DURATION_S:g}s.
The remote XGO constructor sends reset/action 255 when this REPL connects.
"""


def dispatch(connection: RobotDogConnection, words: list[str]) -> bool:
    command, *args = words
    command = command.lower()
    if command in {"quit", "exit"}:
        return False
    if command == "help":
        print(help_text())
    elif command == "actions":
        print_actions()
    elif command == "stop":
        if args: raise ValueError("usage: stop")
        response = connection.send({"command": "stop"})
        print(response["message"])
    elif command == "reset":
        if args: raise ValueError("usage: reset")
        response = connection.send({"command": "reset"})
        print(response["message"])
    elif command in {"forward", "backward", "left", "right", "turn+", "turn-"}:
        if len(args) != 2: raise ValueError(f"usage: {command} <speed> <seconds>")
        speed, duration = number(args[0], "speed"), number(args[1], "seconds")
        axis, limit, sign = {
            "forward": ("x", VX_LIMIT, 1), "backward": ("x", VX_LIMIT, -1),
            "left": ("y", VY_LIMIT, 1), "right": ("y", VY_LIMIT, -1),
            "turn+": ("yaw", VYAW_LIMIT, 1), "turn-": ("yaw", VYAW_LIMIT, -1),
        }[command]
        require_range(abs(speed), 0, limit, "speed")
        require_range(duration, 0.05, MAX_DURATION_S, "duration")
        response = connection.send({"command": "velocity", "axis": axis,
                                    "speed": sign * abs(speed), "duration": duration})
        print(response["message"])
    elif command == "move":
        if len(args) != 4: raise ValueError("usage: move <vx> <vy> <yaw> <seconds>")
        vx, vy, vyaw = number(args[0], "vx"), number(args[1], "vy"), number(args[2], "yaw")
        duration = number(args[3], "seconds")
        require_range(vx, -VX_LIMIT, VX_LIMIT, "vx")
        require_range(vy, -VY_LIMIT, VY_LIMIT, "vy")
        require_range(vyaw, -VYAW_LIMIT, VYAW_LIMIT, "yaw")
        require_range(duration, 0.05, MAX_DURATION_S, "duration")
        response = connection.send({"command": "move", "vx": vx, "vy": vy,
                                    "vyaw": vyaw, "duration": duration})
        print(response["message"])
    elif command == "action":
        if len(args) != 1 or args[0] not in PRESET_ACTIONS:
            raise ValueError("usage: action <name>; type actions")
        action_id, label = PRESET_ACTIONS[args[0]]
        print(f"running {label} (action {action_id})", flush=True)
        response = connection.send({"command": "action", "id": action_id})
        print(response["message"])
    elif command == "pace":
        if len(args) != 1 or args[0] not in {"slow", "normal", "high"}:
            raise ValueError("usage: pace slow|normal|high")
        response = connection.send({"command": "pace", "mode": args[0]})
        print(response["message"])
    elif command == "gait":
        if len(args) != 1 or args[0] not in {"walk", "trot", "high_walk", "slow_trot"}:
            raise ValueError("usage: gait walk|trot|high_walk|slow_trot")
        response = connection.send({"command": "gait", "mode": args[0]})
        print(response["message"])
    elif command == "perform":
        if len(args) != 1 or args[0] not in {"on", "off"}:
            raise ValueError("usage: perform on|off")
        response = connection.send({"command": "perform", "enabled": args[0] == "on"})
        print(response["message"])
    elif command == "arm":
        if len(args) != 2: raise ValueError("usage: arm <x> <z>")
        x, z = number(args[0], "x"), number(args[1], "z")
        require_range(x, *ARM_X_LIMIT, "arm x"); require_range(z, *ARM_Z_LIMIT, "arm z")
        print(connection.send({"command": "arm", "x": x, "z": z})["message"])
    elif command == "arm-polar":
        if len(args) != 2: raise ValueError("usage: arm-polar <theta> <radius>")
        theta, radius = number(args[0], "theta"), number(args[1], "radius")
        require_range(theta, *ARM_THETA_LIMIT, "arm theta")
        require_range(radius, *ARM_RADIUS_LIMIT, "arm radius")
        print(connection.send({"command": "arm-polar", "theta": theta, "radius": radius})["message"])
    elif command == "claw":
        if len(args) != 1: raise ValueError("usage: claw open|close|0..255")
        # XGO claw positions follow the launcher convention: near 0 opens,
        # near 255 closes (confirmed by the bundled ball-catch sequence).
        position = {"open": 0, "close": 255}.get(args[0])
        if position is None: position = int(number(args[0], "claw position"))
        require_range(position, 0, 255, "claw position")
        print(connection.send({"command": "claw", "position": int(position)})["message"])
    elif command == "arm-speed":
        if len(args) != 1: raise ValueError("usage: arm-speed <0..255>")
        speed = int(number(args[0], "arm speed")); require_range(speed, 0, 255, "arm speed")
        print(connection.send({"command": "arm-speed", "speed": speed})["message"])
    elif command in {"battery", "imu", "yaw", "roll", "pitch", "motors"}:
        if args: raise ValueError(f"usage: {command}")
        response = connection.send({"command": "read", "name": command})
        print(response["message"])
    else:
        print(f"unknown command: {command}; type help")
        return True

    if "response" in locals() and not response.get("ok", False):
        print(f"robot error: {response.get('message', 'unknown error')}")
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ssh-config", type=Path, default=DEFAULT_SSH_CONFIG)
    parser.add_argument("--host", default="robotdog")
    args = parser.parse_args()
    if not args.ssh_config.is_file():
        parser.error(f"SSH config not found: {args.ssh_config}")

    print("Starting a persistent SSH command channel. The robot's XGO constructor sends reset/action 255.", flush=True)
    connection = RobotDogConnection(args.ssh_config, args.host)
    print("Type help for commands. Prompt runs locally; commands execute on the robot.\n")
    try:
        while True:
            try:
                line = input("robotdog> ").strip()
            except EOFError:
                break
            if not line:
                continue
            try:
                if not dispatch(connection, shlex.split(line)):
                    break
            except KeyboardInterrupt:
                print("\nInterrupted; leaving the REPL.")
                break
            except (ValueError, IndexError) as exc:
                print(f"error: {exc}")
    except (ConnectionError, BrokenPipeError, OSError) as exc:
        print(f"SSH connection error: {exc}", file=sys.stderr)
        return 1
    finally:
        connection.close()
    print("Disconnected; robot stop commands were sent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
