"""Regressions for delayed feedback and out-of-order joint messages."""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

from sensor_msgs.msg import JointState
from realman_robot_driver.mipo_carry import (
    JointSample, MipoCarryServer, check_tracking, max_error, reference_at,
)


class TimeAlignmentTests(unittest.TestCase):
    def setUp(self):
        self.points = [(0.0, (0.0,) * 6), (1.0, (0.6,) * 6), (2.0, (1.2,) * 6)]
        self.times = [point[0] for point in self.points]

    def test_delayed_feedback_matches_its_sample_time(self):
        # Feedback received at t=1.1 was sampled at t=0.8. The original comparison
        # would see 0.18 rad and abort even though the robot follows perfectly.
        actual = reference_at(self.points, self.times, 0.8)
        sample = JointSample(101.1, 100.8, actual)
        self.assertGreater(max_error(actual, reference_at(self.points, self.times, 1.1)), 0.14)
        check_tracking(sample, self.points, self.times, 100.0)

    def test_real_tracking_error_still_aborts(self):
        sample = JointSample(101.1, 100.8, (0.48, 0.48, 0.29, 0.48, 0.48, 0.48))
        with self.assertRaisesRegex(RuntimeError, "J3"):
            check_tracking(sample, self.points, self.times, 100.0)

    def test_doubled_limit_accepts_previous_error_and_rejects_larger_error(self):
        previous_error = JointSample(101.1, 100.8, (0.30892,) * 6)
        check_tracking(previous_error, self.points, self.times, 100.0, 0.28)
        with self.assertRaisesRegex(RuntimeError, "exceeded 0.14"):
            check_tracking(previous_error, self.points, self.times, 100.0, 0.14)
        excessive_error = JointSample(101.1, 100.8, (0.19,) * 6)
        with self.assertRaisesRegex(RuntimeError, "exceeded 0.28"):
            check_tracking(excessive_error, self.points, self.times, 100.0, 0.28)

    def test_prestart_feedback_and_end_reference(self):
        check_tracking(JointSample(100.01, 99.99, (5.0,) * 6),
                       self.points, self.times, 100.0)
        self.assertEqual(reference_at(self.points, self.times, 3.0), (1.2,) * 6)

    def test_header_timestamp_and_stale_feedback(self):
        server = MipoCarryServer.__new__(MipoCarryServer)
        server.driver = SimpleNamespace(get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_100_000_000)))
        server.snapshots = {}
        msg = JointState()
        msg.name = [f"joint_{j}" for j in range(1, 7)]
        msg.position = [0.48] * 6
        msg.header.stamp.nanosec = 800_000_000
        module = "realman_robot_driver.mipo_carry.time.monotonic"
        with patch(module, return_value=101.1):
            server.record("r", msg)
        self.assertAlmostEqual(server.snapshots["r"].sampled_at, 100.8)
        first = server.snapshots["r"]
        msg.header.stamp.nanosec = 700_000_000
        with patch(module, return_value=101.1):
            server.record("r", msg)
        self.assertIs(server.snapshots["r"], first)
        server.snapshots.update(l=first, m=first)
        with patch(module, return_value=101.16):
            with self.assertRaisesRegex(RuntimeError, "stale"):
                server.snapshot()

    def test_faster_trajectory_uses_profile_speed_limit(self):
        server = MipoCarryServer.__new__(MipoCarryServer)
        server.max_joint_speed = 3.01
        server.targets = [(0.6,) * 6, (1.2,) * 6]
        route = {"joint_names": [f"r_joint_{j}" for j in range(1, 7)],
                 "target_times_s": [0.2, 0.4],
                 "points": [{"time_from_start_s": i * 0.02,
                             "positions": [3.0 * i * 0.02] * 6} for i in range(21)]}
        self.assertEqual(len(server.trajectory(route, (0.0,) * 6)), 21)
        server.max_joint_speed = 0.66
        with self.assertRaisesRegex(ValueError, "joint step"):
            server.trajectory(route, (0.0,) * 6)


if __name__ == "__main__":
    unittest.main()
