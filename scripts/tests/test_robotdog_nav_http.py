#!/usr/bin/env python3
"""HTTP contract tests for the Pi-hosted navigation service."""

from __future__ import annotations

import base64
import importlib.util
import json
import threading
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location("robotdog_nav_web", ROOT / "scripts/robotdog_nav_web.py")
assert SPEC and SPEC.loader
nav = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(nav)


class RobotDogNavHttpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.server = nav.make_server("127.0.0.1", 0, "student", "secret")
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()
        cls.base = f"http://127.0.0.1:{cls.server.server_port}"

    @classmethod
    def tearDownClass(cls) -> None:
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join(timeout=2)

    def request(self, path: str, *, authorized: bool = True, method: str = "GET"):
        headers = {}
        if authorized:
            token = base64.b64encode(b"student:secret").decode("ascii")
            headers["Authorization"] = f"Basic {token}"
        request = Request(self.base + path, headers=headers, method=method)
        try:
            return urlopen(request, timeout=2)
        except HTTPError as error:
            return error

    def test_page_scripts_map_and_status_are_available_same_origin(self) -> None:
        for path, content_type in (
            ("/", "text/html"),
            ("/grid_nav.js", "text/javascript"),
            ("/curve_controller.js", "text/javascript"),
            ("/pose_anchor.js", "text/javascript"),
            ("/maps/sample-3x3-one-obstacle.json", "application/json"),
            ("/api/status", "application/json"),
        ):
            with self.subTest(path=path):
                response = self.request(path)
                self.assertEqual(response.status, 200)
                self.assertIn(content_type, response.headers["Content-Type"])
                body = response.read()
                self.assertGreater(len(body), 0)
                if path == "/api/status":
                    self.assertIn("lidar_session_id", json.loads(body))

    def test_browser_credentials_protect_page_assets_sse_and_api(self) -> None:
        for path, method in (("/", "GET"), ("/grid_nav.js", "GET"),
                             ("/maps/sample-3x3-one-obstacle.json", "GET"),
                             ("/api/status", "GET"), ("/api/events", "GET"),
                             ("/api/lidar/start", "POST")):
            with self.subTest(path=path):
                response = self.request(path, authorized=False, method=method)
                self.assertEqual(response.status, 401)
                self.assertEqual(response.headers.get("WWW-Authenticate"), 'Basic realm="Robotdog navigation"')
        with patch.object(nav, "stop_robot") as stop_robot:
            response = self.request("/api/robot/stop", authorized=False, method="POST")
            self.assertEqual(response.status, 401)
            stop_robot.assert_not_called()

    def test_status_uses_current_service_snapshot(self) -> None:
        snapshot = {"lidar": "idle", "robot_connected": False, "robot_armed": False}
        with patch.object(nav, "status", return_value=snapshot):
            response = self.request("/api/status")
            self.assertEqual(response.status, 200)
            self.assertEqual(response.read(), b'{"lidar": "idle", "robot_connected": false, "robot_armed": false}')

    def test_server_requires_credentials_as_a_pair_and_accepts_explicit_bind(self) -> None:
        with self.assertRaises(ValueError):
            nav.make_server("127.0.0.1", 0, "", "secret")
        with self.assertRaises(ValueError):
            nav.make_server("127.0.0.1", 0, "student", "")
        with self.assertRaises(ValueError):
            nav.make_server("0.0.0.0", 0, "student", "secret")
        with self.assertRaises(ValueError):
            nav.make_server("8.8.8.8", 0, "student", "secret")
        server = nav.make_server("127.0.0.1", 0, "student", "secret")
        try:
            self.assertEqual(server.server_address[0], "127.0.0.1")
        finally:
            server.server_close()

    def test_server_without_credentials_serves_page_and_api_without_auth_prompt(self) -> None:
        server = nav.make_server("127.0.0.1", 0, "", "")
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        base = f"http://127.0.0.1:{server.server_port}"
        try:
            for path in ("/", "/api/status"):
                with self.subTest(path=path):
                    with urlopen(base + path, timeout=2) as response:
                        self.assertEqual(response.status, 200)
                        self.assertGreater(len(response.read()), 0)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)


if __name__ == "__main__":
    unittest.main()
