"""Exercise handoff settling and bounded replanning without any SDK commands."""

import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from realman_robot_driver.mipo_carry import JointSample, MipoCarryServer


def arms(right=0.0):
    return {"l": (0.0,) * 6, "m": (0.0,) * 6, "r": (right,) * 6}


class HandoffTests(unittest.TestCase):
    def stationary_server(self, position, *, publish=True, cancel_at=None):
        server = MipoCarryServer.__new__(MipoCarryServer)
        self.clock = 100.0
        server.mock = True
        server.profile = {}
        server.snapshots = {a: JointSample(99.9, 99.9, q) for a, q in arms().items()}
        goal = SimpleNamespace(is_cancel_requested=False)
        self.last_publish = self.clock

        def wait(dt):
            self.clock = round(self.clock + dt, 8)
            if cancel_at is not None and self.clock >= 100 + cancel_at:
                goal.is_cancel_requested = True
            if publish and self.clock - self.last_publish >= 0.099:
                self.last_publish = self.clock
                for arm, joints in arms(position(self.clock - 100)).items():
                    server.snapshots[arm] = JointSample(self.clock, self.clock, joints)

        server.stopped = SimpleNamespace(is_set=lambda: False, wait=wait)
        return server, goal

    def test_requires_new_feedback_and_stable_window(self):
        server, goal = self.stationary_server(lambda t: 0.0)
        with patch("realman_robot_driver.mipo_carry.time.monotonic", lambda: self.clock):
            self.assertEqual(server.wait_for_stationary(goal), arms())
        self.assertGreaterEqual(self.clock, 100.3)

    def test_residual_motion_uses_settled_start(self):
        server, goal = self.stationary_server(lambda t: min(t, 0.4) * 0.1)
        with patch("realman_robot_driver.mipo_carry.time.monotonic", lambda: self.clock):
            result = server.wait_for_stationary(goal)
        self.assertAlmostEqual(result["r"][0], 0.04)
        self.assertGreaterEqual(self.clock, 100.6)

    def test_continuing_motion_times_out(self):
        server, goal = self.stationary_server(lambda t: t * 0.1)
        with patch("realman_robot_driver.mipo_carry.time.monotonic", lambda: self.clock):
            with self.assertRaisesRegex(RuntimeError, "did not become stationary"):
                server.wait_for_stationary(goal)

    def test_stale_feedback_is_not_stationary(self):
        server, goal = self.stationary_server(lambda t: 0.0, publish=False)
        with patch("realman_robot_driver.mipo_carry.time.monotonic", lambda: self.clock):
            with self.assertRaisesRegex(RuntimeError, "stale"):
                server.wait_for_stationary(goal)

    def test_cancellation_during_settling(self):
        server, goal = self.stationary_server(lambda t: 0.0, cancel_at=0.06)
        with patch("realman_robot_driver.mipo_carry.time.monotonic", lambda: self.clock):
            with self.assertRaisesRegex(RuntimeError, "cancelled"):
                server.wait_for_stationary(goal)
        self.assertLess(self.clock, 100.1)

    def route_server(self):
        server = MipoCarryServer.__new__(MipoCarryServer)
        server.feedback = Mock()
        server.driver = SimpleNamespace(get_logger=lambda: Mock())
        server.plan = Mock(return_value=["route"])
        return server

    def test_one_replan_uses_new_start(self):
        server = self.route_server()
        server.wait_for_stationary = Mock(side_effect=[arms(), arms(0.03)])
        server.snapshot = Mock(side_effect=[arms(0.03), arms(0.03)])
        points, initial = server.prepare_route(object())
        self.assertEqual(initial, arms(0.03))
        self.assertEqual(points, ["route"])
        self.assertEqual(server.plan.call_count, 2)
        self.assertEqual(server.plan.call_args.args[1], arms(0.03))

    def test_repeated_drift_fails_with_diagnostics(self):
        server = self.route_server()
        server.wait_for_stationary = Mock(side_effect=[arms(), arms(0.03)])
        server.snapshot = Mock(side_effect=[arms(0.03), arms(0.06)])
        with self.assertRaisesRegex(RuntimeError, r"r J[1-6].*change=0.03000"):
            server.prepare_route(object())
        self.assertEqual(server.plan.call_count, 2)

    def test_last_instant_drift_sends_no_commands(self):
        server = self.route_server()
        server.snapshot = Mock(return_value=arms(0.03))
        server.driver.adapter = Mock()
        with self.assertRaisesRegex(RuntimeError, "changed while planning"):
            server.play(object(), [(0.0, (0.0,) * 6)], arms())
        self.assertFalse(server.driver.adapter.mock_calls)

    def test_settling_failure_releases_ownership(self):
        server, goal = self.stationary_server(lambda t: 0.0)
        ownership = SimpleNamespace(acquire=Mock(return_value=True), release=Mock())
        server.driver = SimpleNamespace(arm_ownership=ownership, adapter=Mock())
        server.execution = threading.Lock()
        server.command = threading.Lock()
        server.stopped = threading.Event()
        server.locked_out = server.owns_arm = server.streaming = False
        server.feedback = Mock()
        server.prepare_route = Mock(side_effect=RuntimeError("settling failed"))
        goal.abort = Mock()
        result = server.execute(goal)
        self.assertFalse(result.success)
        self.assertEqual(result.message, "settling failed")
        ownership.release.assert_called_once_with("r")
        self.assertFalse(server.execution.locked())
        self.assertFalse(server.driver.adapter.mock_calls)


if __name__ == "__main__":
    unittest.main()
