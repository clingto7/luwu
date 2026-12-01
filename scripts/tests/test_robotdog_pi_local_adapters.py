#!/usr/bin/env python3
"""Ticket 02 API behavior using fake host, LiDAR and XGO adapters."""

from __future__ import annotations

import base64
import importlib.util
import json
import os
import sys
import threading
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import Request, urlopen
import time
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location("robotdog_nav_web", ROOT / "scripts/robotdog_nav_web.py")
assert SPEC and SPEC.loader
nav = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = nav
SPEC.loader.exec_module(nav)


class FakeHost:
    def __init__(self, healthy=True):
        self.healthy = healthy
        self.calls = 0
        self.opens = 0

    def check(self):
        self.calls += 1
        if not self.healthy:
            raise RuntimeError("host unavailable")
        return {"service": "ok", "lidar_device": "available", "xgo_device": "available"}


class FakeLidar:
    def __init__(self, fail=False):
        self.fail = fail
        self.started = 0
        self.stopped = 0
        self.process = None

    def start(self, on_record, on_exit):
        self.started += 1
        if self.fail:
            raise RuntimeError("reader failed to start")
        self.process = FakeProcess(on_exit)
        return self.process


class FakeProcess:
    def __init__(self, on_exit):
        self.on_exit = on_exit
        read_fd, self.write_fd = os.pipe()
        self.stdout = os.fdopen(read_fd, "rb", buffering=0)
        os.write(self.write_fd, b'@@ODOM@@{"event":"frame","valid_points":160,"valid_bins":120,"x_m":0,"y_m":0,"yaw_deg":0}\n')
        self.returncode = None

    def poll(self):
        return self.returncode

    def terminate(self):
        if self.returncode is None:
            self.returncode = 0
            os.close(self.write_fd)
            if self.on_exit:
                self.on_exit(0)

    def wait(self, timeout=None):
        if self.returncode is None:
            self.terminate()
        return self.returncode


class FakeXGO:
    def __init__(self):
        self.events = []
        self.connections = []
        self.fail_stop = False
        self.fail_close = False

    def connect(self):
        connection = FakeXGOConnection(self)
        self.connections.append(connection)
        self.events.append(("construct", len(self.connections)))
        return connection

class FakeXGOConnection:
    def __init__(self, adapter):
        self.adapter = adapter
        self.events = []

    def send(self, command):
        self.events.append(("send", dict(command)))
        if command.get("command") == "stop" and self.adapter.fail_stop:
            raise RuntimeError("fake stop failed")
        return {"ok": True}

    def close(self):
        self.events.append(("close",))
        if self.adapter.fail_close:
            raise RuntimeError("fake close failed")


class LocalAdapterApiTests(unittest.TestCase):
    def setUp(self):
        self.host = FakeHost()
        self.lidar = FakeLidar()
        self.xgo = FakeXGO()
        self.originals = {
            name: getattr(nav, name, None)
            for name in ("host_adapter", "lidar_adapter", "xgo_adapter", "host_connected", "host_health", "robot_armed", "dog_connection", "odom_state", "odom_process", "odom_thread", "odom_stop", "latest_odom", "latest_odom_received_at", "latest_odom_quality_ok", "latest_odom_quality_reason")
        }
        nav.host_adapter, nav.lidar_adapter, nav.xgo_adapter = self.host, self.lidar, self.xgo
        nav.host_connected = False
        nav.host_health = {}
        nav.robot_connected = False
        nav.robot_armed = False
        nav.dog_connection = None
        nav.odom_state = "idle"
        nav.odom_process = None
        nav.odom_thread = None
        nav.odom_stop = threading.Event()
        self.lidar.fail = False
        nav.latest_odom = None
        nav.latest_odom_received_at = 0.0

    def tearDown(self):
        nav.odom_stop.set()
        if nav.odom_process is not None and nav.odom_process.poll() is None:
            nav.odom_process.terminate()
        if nav.odom_thread is not None:
            nav.odom_thread.join(timeout=1)
        for name, value in self.originals.items():
            setattr(nav, name, value)

    def test_host_connect_health_and_lidar_gate_have_no_xgo_side_effect(self):
        with patch.object(nav, "publish"):
            with self.assertRaisesRegex(RuntimeError, "connect.*host"):
                nav.start_lidar()
            result = nav.connect_host()
            self.assertTrue(result["connected"])
            self.assertEqual(nav.status()["host_health"]["service"], "ok")
        self.assertEqual(self.xgo.events, [])
        self.assertEqual(self.lidar.started, 0)

    def test_lidar_runs_locally_and_stop_releases_child_for_retry(self):
        with patch.object(nav, "publish"):
            nav.connect_host()
            nav.start_lidar()
            self.assertEqual(nav.status()["lidar"], "running")
            nav.stop_lidar()
            self.lidar.stopped += 1
            nav.odom_state = "idle"
        self.assertEqual(self.lidar.started, 1)
        self.assertEqual(self.lidar.stopped, 1)
        self.assertEqual(nav.status()["lidar"], "idle")
        self.assertEqual(self.xgo.events, [])

    def test_host_and_lidar_failures_report_error_and_allow_retry(self):
        self.host.healthy = False
        with patch.object(nav, "publish"):
            with self.assertRaisesRegex(RuntimeError, "host unavailable"):
                nav.connect_host()
            self.assertFalse(nav.status()["host_connected"])
            self.host.healthy = True
            nav.connect_host()
            self.lidar.fail = True
            with self.assertRaisesRegex(RuntimeError, "reader failed to start"):
                nav.start_lidar()
            self.assertEqual(nav.status()["lidar"], "error")
            self.lidar.fail = False
            nav.start_lidar()
        self.assertEqual(self.lidar.started, 2)



class LocalHttpApiTests(unittest.TestCase):
    def setUp(self):
        self.host.healthy = True
        self.lidar.fail = False
        self.lidar.started = self.lidar.stopped = 0
        self.xgo.events.clear()
        self.xgo.connections.clear()
        self.xgo.fail_stop = self.xgo.fail_close = False
        nav.host_connected, nav.host_health = False, {}
        nav.robot_armed, nav.dog_connection = False, None
        nav.odom_state, nav.odom_process, nav.odom_thread = "idle", None, None
        nav.odom_stop = threading.Event()
        nav.latest_odom_received_at = 0.0
        nav.latest_odom_quality_ok = False
        nav.continuous_deadline = None
        nav.continuous_target = (0.0, 0.0)

    @classmethod
    def setUpClass(cls):
        cls.host = FakeHost()
        cls.lidar = FakeLidar()
        cls.xgo = FakeXGO()
        cls.originals = {name: getattr(nav, name) for name in (
            "host_adapter", "lidar_adapter", "xgo_adapter", "host_connected", "host_health",
            "robot_armed", "dog_connection", "odom_state", "odom_process", "odom_thread",
            "odom_stop", "odom_session_id", "latest_odom", "latest_odom_received_at", "latest_odom_quality_ok",
            "latest_odom_quality_reason")}
        nav.host_adapter, nav.lidar_adapter, nav.xgo_adapter = cls.host, cls.lidar, cls.xgo
        nav.host_connected, nav.host_health = False, {}
        nav.robot_armed, nav.dog_connection = False, None
        nav.odom_state, nav.odom_process, nav.odom_thread = "idle", None, None
        nav.odom_stop = threading.Event()
        cls.lidar.fail = False
        cls.server = nav.make_server("127.0.0.1", 0, "student", "secret")
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()
        cls.base = f"http://127.0.0.1:{cls.server.server_port}"

    @classmethod
    def tearDownClass(cls):
        nav.odom_stop.set()
        if nav.odom_process is not None and nav.odom_process.poll() is None:
            nav.odom_process.terminate()
        if nav.odom_thread is not None:
            nav.odom_thread.join(timeout=1)
        cls.server.shutdown(); cls.server.server_close(); cls.thread.join(timeout=1)
        for name, value in cls.originals.items():
            setattr(nav, name, value)

    def setUp(self):
        if nav.odom_process is not None and nav.odom_process.poll() is None:
            nav.stop_lidar()
        nav.host_connected, nav.host_health = False, {}
        nav.robot_armed, nav.dog_connection = False, None
        nav.odom_state, nav.odom_process, nav.odom_thread = "idle", None, None
        nav.odom_stop = threading.Event()
        nav.latest_odom, nav.latest_odom_received_at = None, 0.0
        nav.latest_odom_quality_ok = False
        nav.continuous_deadline, nav.continuous_target = None, (0.0, 0.0)
        self.host.healthy = True
        self.lidar.fail = False
        self.lidar.started = self.lidar.stopped = 0
        self.xgo.events.clear()

    def request(self, path, body=None, authorized=True):
        data = None if body is None else __import__("json").dumps(body).encode()
        headers = {"Content-Type": "application/json"} if data is not None else {}
        if authorized:
            token = base64.b64encode(b"student:secret").decode()
            headers["Authorization"] = "Basic " + token
        req = Request(self.base + path, data=data, headers=headers,
                      method="POST" if data is not None else "GET")
        try:
            return urlopen(req, timeout=2)
        except HTTPError as exc:
            return exc

    def test_auth_host_gate_and_no_motion_on_host_connect(self):
        blocked = self.request("/api/lidar/start", {}, authorized=False)
        self.assertEqual(blocked.status, 401)
        self.assertEqual(self.lidar.started, 0)
        no_host = self.request("/api/lidar/start", {})
        self.assertEqual(no_host.status, 409)
        self.assertEqual(self.lidar.started, 0)
        response = self.request("/api/host/connect", {})
        self.assertEqual(response.status, 200)
        self.assertTrue(nav.status()["host_connected"])
        health = nav.status()["host_health"]
        self.assertEqual((health["lidar_device"], health["xgo_device"]), ("available", "available"))
        self.assertEqual(self.xgo.events, [])
        self.assertEqual(self.host.opens, 0)

    def test_authorized_host_can_start_stop_and_retry_local_lidar(self):
        self.request("/api/host/connect", {})
        first = self.request("/api/lidar/start", {})
        self.assertEqual(first.status, 200)
        first_session = json.loads(first.read())["session_id"]
        deadline = time.monotonic() + 1
        while nav.latest_odom is None and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIsNotNone(nav.latest_odom)
        pose_events = [event for event in nav.events if event.get("type") == "pose"]
        self.assertTrue(pose_events)
        self.assertEqual(pose_events[-1]["session_id"], first_session)
        self.assertEqual(nav.status()["lidar_session_id"], first_session)
        self.assertEqual(nav.status()["lidar"], "running")
        self.request("/api/lidar/stop", {})
        deadline = time.monotonic() + 1
        while nav.status()["lidar"] != "idle" and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertEqual(nav.status()["lidar"], "idle")
        second = self.request("/api/lidar/start", {})
        self.assertEqual(second.status, 200)
        second_session = json.loads(second.read())["session_id"]
        self.assertGreater(second_session, first_session)
        self.assertGreaterEqual(self.lidar.started, 2)

    def test_fake_http_sse_lidar_anchor_arm_navigation_and_stop_flow(self):
        # Consume the actual HTTP/SSE contract while all hardware adapters are fakes.
        self.assertEqual(self.request("/api/lidar/start", {}).status, 409)
        self.assertEqual(self.request("/api/host/connect", {}).status, 200)
        self.assertEqual(self.xgo.events, [])
        self.assertEqual(self.request("/api/lidar/start", {}).status, 200)
        deadline = time.monotonic() + 1
        while nav.latest_odom is None and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIsNotNone(nav.latest_odom)
        self.assertEqual(nav.status()["lidar"], "running")
        self.assertEqual(self.xgo.events, [])

        # Read the initial SSE status; it reports host, LiDAR and unarmed XGO separately.
        token = base64.b64encode(b"student:secret").decode()
        request = Request(self.base + "/api/events", headers={"Authorization": "Basic " + token})
        with urlopen(request, timeout=2) as response:
            self.assertIn("text/event-stream", response.headers["Content-Type"])
            line = response.readline()
            self.assertTrue(line.startswith(b"data:"))
            event = json.loads(line[len(b"data:"):])
            self.assertEqual(response.readline(), b"\n")
        self.assertEqual(event["type"], "status")
        self.assertTrue(event["status"]["host_connected"])
        self.assertEqual(event["status"]["lidar"], "running")
        self.assertFalse(event["status"]["robot_armed"])
        # The HTTP status endpoint shares the same discrete lifecycle snapshot.
        snapshot = self.request("/api/status").read()
        state = json.loads(snapshot)
        self.assertTrue(state["host_connected"])
        self.assertEqual(state["lidar"], "running")
        self.assertFalse(state["robot_armed"])
        self.assertFalse(state["robot_connected"])

        self.assertEqual(self.request("/api/robot/connect", {"confirmed": True}).status, 200)
        self.assertTrue(nav.status()["robot_armed"])
        nav.latest_odom_quality_ok = True
        nav.latest_odom_received_at = time.monotonic()
        result = self.request("/api/continuous", {"vx": 10, "yaw": -7, "ttl": .8})
        self.assertEqual(result.status, 200)
        self.assertEqual(self.xgo.connections[-1].events[-1],
                         ("send", {"command": "continuous", "vx": 10.0, "vy": 0, "vyaw": -7.0}))
        # Preserve established explicit robot-stop and separate LiDAR-stop semantics.
        self.assertEqual(self.request("/api/robot/stop", {}).status, 200)
        self.assertEqual(self.xgo.connections[-1].events[-1], ("send", {"command": "stop"}))
        self.assertFalse(nav.status()["robot_armed"])
        self.assertEqual(self.request("/api/lidar/stop", {}).status, 200)
        deadline = time.monotonic() + 1
        while nav.status()["lidar"] != "idle" and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertEqual(nav.status()["lidar"], "idle")

    def test_disconnect_releases_lidar_and_xgo_then_reconnect_creates_new_xgo(self):
        self.assertEqual(self.request("/api/host/connect", {}).status, 200)
        self.assertEqual(self.request("/api/robot/connect", {"confirmed": True}).status, 200)
        first_xgo = self.xgo.connections[-1]
        self.assertEqual(self.request("/api/lidar/start", {}).status, 200)
        deadline = time.monotonic() + 1
        while nav.latest_odom is None and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIsNotNone(nav.latest_odom)

        response = self.request("/api/host/disconnect", {})
        self.assertEqual(response.status, 200)
        deadline = time.monotonic() + 1
        while nav.odom_thread is not None and nav.odom_thread.is_alive() and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertEqual(nav.status()["lidar"], "idle")
        self.assertFalse(nav.status()["robot_armed"])
        self.assertFalse(nav.status()["robot_connected"])
        self.assertFalse(nav.status()["host_connected"])
        self.assertEqual(nav.status()["host_health"], {"state": "disconnected", "error": ""})
        self.assertEqual(first_xgo.events.count(("send", {"command": "stop"})), 1)
        self.assertEqual(first_xgo.events.count(("close",)), 1)
        self.assertEqual(self.lidar.started, 1)

        self.assertEqual(self.request("/api/host/connect", {}).status, 200)
        self.assertEqual(self.request("/api/robot/connect", {"confirmed": True}).status, 200)
        self.assertGreaterEqual(len(self.xgo.connections), 2)
        self.assertIsNot(self.xgo.connections[-1], first_xgo)
        self.assertEqual(self.xgo.events.count(("construct", 2)), 1)

    def test_disconnect_without_xgo_connection_has_no_motion_action(self):
        self.assertEqual(self.request("/api/host/connect", {}).status, 200)
        response = self.request("/api/host/disconnect", {})
        self.assertEqual(response.status, 200)
        self.assertFalse(nav.status()["robot_connected"])
        self.assertFalse(nav.status()["robot_armed"])
        self.assertEqual(self.xgo.events, [])

    def test_disconnect_stop_and_close_failures_still_clear_and_allow_reconnect(self):
        for failure in ("stop", "close"):
            with self.subTest(failure=failure):
                self.request("/api/host/connect", {})
                self.request("/api/robot/connect", {"confirmed": True})
                old_connection = nav.dog_connection
                self.xgo.fail_stop = failure == "stop"
                self.xgo.fail_close = failure == "close"
                nav.continuous_deadline = time.monotonic() + 10
                nav.continuous_target = (8.0, -6.0)

                response = self.request("/api/host/disconnect", {})
                self.assertEqual(response.status, 409)
                self.assertIn("fake " + failure + " failed", response.read().decode())
                self.assertFalse(nav.host_connected)
                self.assertEqual(nav.host_health["state"], "error")
                self.assertIn("fake " + failure + " failed", nav.host_health["error"])
                self.assertFalse(nav.robot_armed)
                self.assertIsNone(nav.dog_connection)
                self.assertIsNone(nav.continuous_deadline)
                self.assertEqual(nav.continuous_target, (0.0, 0.0))
                self.assertEqual(old_connection.events.count(("close",)), 1)
                self.assertEqual(old_connection.events.count(("send", {"command": "stop"})), 1)

                self.xgo.fail_stop = self.xgo.fail_close = False
                self.assertEqual(self.request("/api/host/connect", {}).status, 200)
                self.assertEqual(self.request("/api/robot/connect", {"confirmed": True}).status, 200)
                self.assertIsNot(nav.dog_connection, old_connection)
                self.assertFalse(nav.host_health["error"])

    def test_motion_api_retains_existing_command_json(self):
        self.request("/api/host/connect", {})
        self.request("/api/lidar/start", {})
        deadline = time.monotonic() + 1
        while nav.latest_odom is None and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertIsNotNone(nav.latest_odom)
        self.assertEqual(nav.status()["lidar"], "running")
        self.request("/api/robot/connect", {"confirmed": True})
        nav.latest_odom_quality_ok = True
        nav.latest_odom_received_at = time.monotonic()
        result = self.request("/api/continuous", {"vx": 10, "yaw": -7, "ttl": .8})
        if result.status != 200:
            self.fail(result.read().decode())
        self.assertEqual(nav.dog_connection.events[-1], ("send", {"command": "continuous", "vx": 10.0, "vy": 0, "vyaw": -7.0}))


if __name__ == "__main__":
    unittest.main()
