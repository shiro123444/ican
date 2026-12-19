"""Read-only training snapshot tests. No ROS, camera, sockets or serial I/O."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "car"))
import racecar_web as web


def handler():
    bridge = SimpleNamespace(
        available=True, safety=True, guard_yaw_offset=0., steer_trim=0., subscribers=lambda: 1,
        has_map=lambda: False, lock_state=lambda: {"latched": False, "lin": 1500},
        guard_status=lambda: {"on": True, "scan": True, "front": .94},
        steer_center_status=lambda: {"driver_verified": True, "deg": 0},
        steer_return_status=lambda: {"active": False},
        drift_status=lambda: {"imu_age": .05},
    )
    obj = object.__new__(web.make_handler(None, bridge))
    obj.path = "/api/status?scope=training"
    obj._json = lambda data: data
    return obj, bridge


class SnapshotTest(unittest.TestCase):
    def test_current_state_without_dashboard_work(self):
        obj, bridge = handler()
        action = Mock()
        action.status.return_value = {"key": "car", "running": False, "external": True}
        with patch.dict(web.PROCESSES, {"car": action}, clear=True), \
                patch.object(obj, "_sensors", side_effect=AssertionError), \
                patch.object(web, "viz_state", side_effect=AssertionError), \
                patch.object(web, "gui_state", side_effect=AssertionError):
            data = obj.do_GET()
            self.assertTrue(data["driver_ready"] and data["safety"])
            self.assertTrue(data["actions"][0]["external"])
            self.assertTrue(data["guard"]["on"])
            self.assertEqual(data["lock"]["lin"], 1500)
            self.assertEqual(data["drift"]["imu_age"], .05)
            self.assertFalse(data["race"]["running"])
            self.assertNotIn("teleop_recent", data)
            bridge.guard_status = lambda: {"on": True, "scan": False}
            bridge.subscribers = lambda: 0
            self.assertFalse(obj.do_GET()["guard"]["scan"])
            self.assertFalse(obj.do_GET()["driver_ready"])

    def test_full_dashboard_has_all_motion_fields(self):
        obj, _ = handler()
        with patch.object(web, "gui_state", return_value={}), \
                patch.object(web, "viz_state", return_value={}), \
                patch.object(web, "proc_snapshot", return_value=()):
            light = obj.do_GET()
            obj.path = "/api/status"
            full = obj.do_GET()
        self.assertFalse(set(light) - set(full))
        self.assertIn("tasks", full["race"])
        self.assertIn("sensors", full)
        self.assertEqual(full["guard"], light["guard"])
        self.assertEqual(full["lock"], light["lock"])


if __name__ == '__main__':
    unittest.main()
