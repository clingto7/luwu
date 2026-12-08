"""Hardware-check decisions with simulated odometry and XGO; no serial access."""

import importlib.util
import io
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

SCRIPT = Path(__file__).resolve().parents[1] / "check_robotdog_hardware.py"
SPEC = importlib.util.spec_from_file_location("check_robotdog_hardware", SCRIPT)
check = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(check)


def pose(x=0.0, yaw=0.0, points=300):
    return {"x_m": x, "y_m": 0.0, "yaw_deg": yaw,
            "valid_points": points, "valid_bins": 250}


class FakeStream:
    def __init__(self, forward=0.08):
        self.samples = iter([(5, pose()), (7, pose()), (7, pose()),
                             (13, pose(forward)), (16, pose(forward)),
                             (20, pose(forward, -10)), (23, pose(forward, -10))])
        self.closed = False

    def __enter__(self):
        return self

    def fresh(self, min_count, timeout=8):
        count, frame = next(self.samples)
        if count < min_count:
            raise AssertionError(f"sample {count} did not meet {min_count}")
        return count, frame

    def __exit__(self, *_):
        self.closed = True


class FakeDog:
    instances = []

    def __init__(self, port):
        self.port = port
        self.actions = []
        self.ser = types.SimpleNamespace(is_open=True, close=self.close)
        self.instances.append(self)

    def move_x(self, speed, runtime):
        self.actions.append(("move_x", speed, runtime))

    def turn(self, speed, runtime):
        self.actions.append(("turn", speed, runtime))

    def stop(self):
        self.actions.append(("stop",))

    def close(self):
        self.ser.is_open = False


class CheckTests(unittest.TestCase):
    def test_pose_quality_and_wrapped_angle(self):
        self.assertTrue(check.valid_pose(pose()))
        self.assertFalse(check.valid_pose(pose(points=10)))
        self.assertFalse(check.valid_pose({"x_m": float("nan")}))
        self.assertEqual(check.angle_change(179, -179), 2)

    def test_motion_requires_interactive_terminal(self):
        with patch.object(check.sys, "stdin", io.StringIO("MOVE\n")):
            self.assertFalse(check.run_motion()[0]["ok"])

    def test_motion_confirms_movement_and_closes_driver(self):
        stream = FakeStream()
        FakeDog.instances.clear()
        fake_module = types.SimpleNamespace(XGO=FakeDog)
        with patch.object(check, "OdomStream", return_value=stream), \
             patch.object(check.time, "sleep"), \
             patch.object(check.sys, "stdin", types.SimpleNamespace(isatty=lambda: True)), \
             patch("builtins.input", return_value="MOVE"), \
             patch.dict(sys.modules, {"xgolib": fake_module}):
            checks = check.run_motion()
        self.assertEqual([item["ok"] for item in checks], [True, True])
        self.assertTrue(stream.closed)
        self.assertFalse(FakeDog.instances[0].ser.is_open)
        self.assertIn(("turn", 10, 0.7), FakeDog.instances[0].actions)
        self.assertEqual(FakeDog.instances[0].actions[-1], ("stop",))

    def test_no_forward_motion_skips_turn_and_stops(self):
        stream = FakeStream(forward=0.0)
        FakeDog.instances.clear()
        with patch.object(check, "OdomStream", return_value=stream), \
             patch.object(check.time, "sleep"), \
             patch.object(check.sys, "stdin", types.SimpleNamespace(isatty=lambda: True)), \
             patch("builtins.input", return_value="MOVE"), \
             patch.dict(sys.modules, {"xgolib": types.SimpleNamespace(XGO=FakeDog)}):
            checks = check.run_motion()
        self.assertEqual(len(checks), 1)
        self.assertFalse(checks[0]["ok"])
        self.assertNotIn(("turn", 10, 0.7), FakeDog.instances[0].actions)
        self.assertTrue(stream.closed)
        self.assertFalse(FakeDog.instances[0].ser.is_open)


if __name__ == "__main__":
    unittest.main()
