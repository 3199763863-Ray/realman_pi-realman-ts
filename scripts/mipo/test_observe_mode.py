"""Diagnostic mode and endpoint holding with a delayed simulated controller."""

import math
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from realman_robot_driver.mipo_carry import JointSample, MipoCarryServer


class ObserveModeTests(unittest.TestCase):
    def fixture(self, *, enabled=False, frozen=False, cancel=False, stale=False,
                neighbour=False, sdk_failure=False, toggle=None):
        server = MipoCarryServer.__new__(MipoCarryServer)
        state = {"time": 100.0, "actual": 0.0, "target": 0.0,
                 "published": 99.9, "enabled": enabled, "stopped": False}
        initial = {a: (0.0,) * 6 for a in ("l", "m", "r")}
        server.snapshots = {a: JointSample(99.99, 99.99, q) for a, q in initial.items()}
        goal = SimpleNamespace(is_cancel_requested=False, succeed=Mock(), abort=Mock(), canceled=Mock())

        def wait(dt):
            if not frozen:
                state["actual"] = state["target"] + (state["actual"] - state["target"]) * math.exp(-dt / 0.5)
            state["time"] = round(state["time"] + dt, 9)
            elapsed = state["time"] - 100.0
            if toggle is not None and elapsed >= 0.3:
                state["enabled"] = toggle
            if cancel and elapsed >= 1.2:
                goal.is_cancel_requested = True
            if stale and elapsed >= 1.1:
                return
            if state["time"] - state["published"] >= 0.099:
                state["published"] = state["time"]
                for arm in ("l", "m", "r"):
                    q = state["actual"] if arm == "r" else (0.02 if neighbour and arm == "l" and elapsed >= 1.1 else 0.0)
                    server.snapshots[arm] = JointSample(state["time"], state["time"], (q,) * 6)

        def send(degrees, follow, mode, radio):
            if sdk_failure and state["time"] >= 101.1:
                return -1
            state["target"] = math.radians(degrees[0])
            return 0

        server.driver = SimpleNamespace(
            adapter=SimpleNamespace(movej_canfd=Mock(side_effect=send), stop=Mock(return_value=0)),
            arm_ownership=SimpleNamespace(acquire=lambda arm: True, release=Mock()),
            motion_coordinator=SimpleNamespace(event_channel_recovery_required=False),
            coordinate_manager=SimpleNamespace(motion_allowed=lambda arm: True),
            get_logger=lambda: Mock(),
            get_parameter=lambda name: SimpleNamespace(value=state["enabled"]),
        )
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        server.profile = {"tracking_log_dir": temporary.name}
        server.mock = False
        server.tracking_error_limit = 0.28
        server.release_settle_timeout = 5.0
        server.execution = threading.Lock()
        server.command = threading.Lock()
        server.stopped = SimpleNamespace(clear=lambda: state.update(stopped=False),
                                         is_set=lambda: state["stopped"], wait=wait)
        server.locked_out = server.owns_arm = server.streaming = False
        points = [(i * 0.02, (i * 0.02,) * 6) for i in range(51)]
        server.prepare_route = Mock(return_value=(points, initial))
        server.feedback = Mock()
        return server, goal, state

    def run_fixture(self, **options):
        server, goal, state = self.fixture(**options)
        with patch("realman_robot_driver.mipo_carry.time.monotonic", lambda: state["time"]):
            result = server.execute(goal)
        server.driver.adapter.stop.assert_called_once()
        server.driver.arm_ownership.release.assert_called_once_with("r")
        self.assertFalse(server.execution.locked())
        return server, goal, state, result

    def test_observe_mode_completes_after_tracking_error_and_holds_until_arrival(self):
        server, goal, state, result = self.run_fixture()
        self.assertTrue(result.success, result.message)
        self.assertGreater(server.tracking_trace["peak_tracking_error_rad"], 0.28)
        self.assertGreater(state["time"], 102.0)
        self.assertLess(abs(state["actual"] - 1.0), 0.008)
        self.assertGreater(sum(c["phase"] == "hold" for c in server.tracking_trace["commands"]), 10)
        goal.succeed.assert_called_once()

    def test_enabled_switch_still_aborts(self):
        server, goal, state, result = self.run_fixture(enabled=True)
        self.assertFalse(result.success)
        self.assertIn("exceeded 0.28", result.message)
        self.assertLess(state["time"], 101.0)

    def test_switch_can_be_disabled_during_execution(self):
        _, _, _, result = self.run_fixture(enabled=True, toggle=False)
        self.assertTrue(result.success, result.message)

    def test_switch_can_be_enabled_during_execution(self):
        _, _, _, result = self.run_fixture(enabled=False, toggle=True)
        self.assertFalse(result.success)
        self.assertIn("exceeded 0.28", result.message)

    def test_stationary_wrong_endpoint_times_out(self):
        _, goal, state, result = self.run_fixture(frozen=True)
        self.assertFalse(result.success)
        self.assertIn("did not settle", result.message)
        self.assertGreaterEqual(state["time"], 106.0)
        goal.succeed.assert_not_called()

    def test_cancellation_during_holding_still_stops(self):
        _, goal, _, result = self.run_fixture(cancel=True)
        self.assertFalse(result.success)
        self.assertIn("cancelled", result.message)
        goal.canceled.assert_called_once()

    def test_stale_feedback_during_holding_still_stops(self):
        _, _, _, result = self.run_fixture(stale=True)
        self.assertFalse(result.success)
        self.assertIn("stale", result.message)

    def test_neighbour_movement_during_holding_still_stops(self):
        _, _, _, result = self.run_fixture(neighbour=True)
        self.assertFalse(result.success)
        self.assertIn("neighbouring arm", result.message)

    def test_sdk_error_during_holding_still_stops(self):
        _, _, _, result = self.run_fixture(sdk_failure=True)
        self.assertFalse(result.success)
        self.assertIn("SDK status -1", result.message)

    def test_ros_boolean_parameter_is_runtime_switch(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        rclpy.init()
        node = Node("mipo_tracking_switch_test")
        try:
            node.declare_parameter("mipo_tracking_error_check_enabled", False)
            server = MipoCarryServer.__new__(MipoCarryServer)
            server.driver = node
            self.assertFalse(server.tracking_check_enabled())
            result = node.set_parameters([Parameter("mipo_tracking_error_check_enabled", value=True)])
            self.assertTrue(result[0].successful)
            self.assertTrue(server.tracking_check_enabled())
            result = node.set_parameters([Parameter("mipo_tracking_error_check_enabled", value="false")])
            self.assertFalse(result[0].successful)
            self.assertTrue(server.tracking_check_enabled())
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
