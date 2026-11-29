"""Check physical execution diagnostics with an in-memory SDK substitute."""

import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from realman_robot_driver.mipo_carry import JointSample, MipoCarryServer


class TrackingTraceTests(unittest.TestCase):
    def test_trace_is_flushed_after_stop_and_contains_reference_and_feedback(self):
        with tempfile.TemporaryDirectory() as directory:
            server = MipoCarryServer.__new__(MipoCarryServer)
            clock = [100.0]
            initial = {a: (0.0,) * 6 for a in ("l", "m", "r")}
            server.snapshots = {a: JointSample(99.99, 99.99, q) for a, q in initial.items()}
            points = [(i * 0.02, (i * 0.008,) * 6) for i in range(6)]

            def wait(dt):
                clock[0] += dt
                last = server.snapshots["r"]
                server.snapshots["r"] = JointSample(clock[0], clock[0], last.positions)

            def send(degrees, follow, mode, radio):
                self.assertFalse(list(Path(directory).iterdir()), "disk I/O during streaming")
                self.assertEqual((follow, mode, radio), (False, 0, 0))
                return 0

            def stop():
                self.assertFalse(list(Path(directory).iterdir()), "trace flushed before stop")
                return 0

            # Refresh the simulated feedback after each successful command.
            def send_and_follow(degrees, follow, mode, radio):
                import math
                status = send(degrees, follow, mode, radio)
                q = tuple(math.radians(q) for q in degrees)
                server.snapshots["r"] = JointSample(clock[0], clock[0], q)
                return status

            server.driver = SimpleNamespace(
                adapter=SimpleNamespace(movej_canfd=Mock(side_effect=send_and_follow),
                                        stop=Mock(side_effect=stop)),
                arm_ownership=SimpleNamespace(acquire=lambda arm: True, release=Mock()),
                motion_coordinator=SimpleNamespace(event_channel_recovery_required=False),
                coordinate_manager=SimpleNamespace(motion_allowed=lambda arm: True),
                get_logger=lambda: Mock(),
                get_parameter=lambda name: SimpleNamespace(value=True),
            )
            server.mock = False
            server.profile = {"tracking_log_dir": directory}
            server.tracking_error_limit = 0.28
            server.release_settle_timeout = 1.5
            server.execution = threading.Lock()
            server.command = threading.Lock()
            server.stopped = SimpleNamespace(clear=lambda: None, is_set=lambda: False, wait=wait)
            server.locked_out = server.owns_arm = server.streaming = False
            server.prepare_route = Mock(return_value=(points, initial))
            server.feedback = Mock()
            goal = SimpleNamespace(is_cancel_requested=False, succeed=Mock(), abort=Mock())
            with patch("realman_robot_driver.mipo_carry.time.monotonic", lambda: clock[0]):
                result = server.execute(goal)
            self.assertTrue(result.success, result.message)
            server.driver.adapter.stop.assert_called_once()
            goal.succeed.assert_called_once()
            files = list(Path(directory).glob("carry-*.json"))
            self.assertEqual(len(files), 1)
            trace = json.loads(files[0].read_text())
            self.assertTrue(trace["success"])
            self.assertEqual(trace["limit_rad"], 0.28)
            self.assertEqual(len(trace["reference"]), 6)
            self.assertEqual(sum(c["phase"] == "trajectory" for c in trace["commands"]), 6)
            self.assertGreater(sum(c["phase"] == "hold" for c in trace["commands"]), 0)
            self.assertGreaterEqual(len(trace["samples"]), 5)
            self.assertTrue(all(p["sdk_status"] == 0 for p in trace["commands"]))


if __name__ == "__main__":
    unittest.main()
