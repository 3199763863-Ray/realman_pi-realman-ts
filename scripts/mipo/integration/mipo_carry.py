"""Plan and play a timed carry under the right-arm driver's ownership."""

import json
import math
import threading
import time
import uuid
from bisect import bisect_right
from dataclasses import dataclass
from pathlib import Path

from rclpy.action import ActionServer, CancelResponse
from rclpy.qos import qos_profile_sensor_data
from realman_msgs.action import MipoCarry
from sensor_msgs.msg import JointState
import yaml


def six(values):
    if len(values) != 6 or not all(math.isfinite(value) for value in values):
        raise ValueError("expected six finite joint positions")
    return tuple(values)


def max_error(left, right):
    return max(abs(a - b) for a, b in zip(left, right))


@dataclass(frozen=True)
class JointSample:
    received_at: float
    sampled_at: float
    positions: tuple


def reference_at(points, times, elapsed):
    index = bisect_right(times, elapsed)
    if index == 0:
        return points[0][1]
    if index == len(points):
        return points[-1][1]
    ta, qa = points[index - 1]
    tb, qb = points[index]
    fraction = (elapsed - ta) / (tb - ta)
    return tuple(a + fraction * (b - a) for a, b in zip(qa, qb))


def check_tracking(sample, points, times, started_at, limit=0.14):
    elapsed = sample.sampled_at - started_at
    if elapsed < 0:
        return
    expected = reference_at(points, times, elapsed)
    errors = [abs(a - b) for a, b in zip(sample.positions, expected)]
    joint = max(range(6), key=errors.__getitem__)
    if errors[joint] > limit:
        raise RuntimeError(
            f"right-arm aligned tracking error exceeded {limit:g} rad: J{joint + 1}, "
            f"sample_t={elapsed:.3f}s, reference={expected[joint]:.5f}, "
            f"actual={sample.positions[joint]:.5f}, error={errors[joint]:.5f} rad"
        )


class MipoCarryServer:
    def __init__(self, driver, profile_path):
        from websockets.sync.client import connect

        self.connect = connect
        self.driver = driver
        self.snapshots = {}
        self.stopped = threading.Event()
        self.execution = threading.Lock()
        self.command = threading.Lock()
        self.owns_arm = False
        self.streaming = False
        self.locked_out = False
        profile_path = Path(profile_path)
        self.profile = yaml.safe_load(profile_path.read_text())
        self.scene = self.profile["scene_id"]
        self.max_joint_speed = float(self.profile.get("max_joint_speed_rad_s", 0.66))
        if not math.isfinite(self.max_joint_speed) or self.max_joint_speed <= 0:
            raise ValueError("invalid MIPO joint speed limit")
        self.tracking_error_limit = float(self.profile.get("tracking_error_limit_rad", 0.14))
        if not math.isfinite(self.tracking_error_limit) or self.tracking_error_limit <= 0:
            raise ValueError("invalid MIPO tracking error limit")
        enabled = self.profile.get("tracking_error_check_enabled", True)
        if type(enabled) is not bool:
            raise ValueError("invalid MIPO tracking error check switch")
        driver.declare_parameter("mipo_tracking_error_check_enabled", enabled)
        self.release_settle_timeout = float(self.profile.get("release_settle_timeout_s", 1.5))
        if not math.isfinite(self.release_settle_timeout) or self.release_settle_timeout <= 0:
            raise ValueError("invalid MIPO release settling timeout")
        self.mock = driver.mock_mode
        if not self.mock and self.profile.get("hardware_enabled") is not True:
            raise ValueError("the MIPO profile does not enable execution on hardware")
        self.targets = []
        for key in ("waypoint", "release"):
            record = yaml.safe_load((profile_path.parent / self.profile[key]).read_text())
            if record["arm"] != "r":
                raise ValueError(f"{key} must be a recorded right-arm position")
            self.targets.append(six(record["joint_positions_rad"]))
        self.subs = [driver.create_subscription(
            JointState, f"/{arm}/joint_states",
            lambda state, arm=arm: self.record(arm, state), qos_profile_sensor_data,
        ) for arm in ("l", "m", "r")]
        self.action = ActionServer(driver, MipoCarry, "mipo_carry", self.execute,
                                   cancel_callback=self.cancel,
                                   callback_group=driver.motion_callback_group)

    def record(self, arm, msg):
        names = [f"joint_{joint}" for joint in range(1, 7)]
        if set(names) <= set(msg.name):
            received = time.monotonic()
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            age = (self.driver.get_clock().now().nanoseconds - stamp_ns) / 1e9
            if stamp_ns <= 0 or age < -0.01 or age > 0.35:
                return
            sample = JointSample(received, received - max(age, 0.0),
                                 six([msg.position[msg.name.index(j)] for j in names]))
            previous = self.snapshots.get(arm)
            if previous is None or sample.sampled_at > previous.sampled_at:
                self.snapshots[arm] = sample

    def snapshot(self):
        now = time.monotonic()
        result = {}
        for arm in ("l", "m", "r"):
            sample = self.snapshots.get(arm)
            if sample is None or now - sample.sampled_at > 0.35:
                raise RuntimeError(f"{arm} joint feedback is stale")
            result[arm] = sample.positions
        return result

    def wait_for_stationary(self, goal):
        started = time.monotonic()
        baseline = None
        stable_since = None
        last_stamps = None
        while time.monotonic() - started < 3.0:
            self.check(goal)
            self.snapshot()  # Keep the normal stale-feedback rejection.
            samples = {arm: self.snapshots[arm] for arm in ("l", "m", "r")}
            stamps = tuple(sample.sampled_at for sample in samples.values())
            if min(stamps) >= started and (
                last_stamps is None or all(a > b for a, b in zip(stamps, last_stamps))
            ):
                current = {arm: sample.positions for arm, sample in samples.items()}
                last_stamps = stamps
                if baseline is None or any(
                    max_error(current[arm], baseline[arm]) > 0.002 for arm in current
                ):
                    baseline = current
                    stable_since = min(stamps)
                elif min(stamps) - stable_since >= 0.2:
                    return current
            self.stopped.wait(0.02)
        raise RuntimeError("arms did not become stationary after policy stop within 3 s")

    @staticmethod
    def start_drift(initial, current):
        errors = [(abs(a - b), arm, j + 1)
                  for arm in initial
                  for j, (a, b) in enumerate(zip(initial[arm], current[arm]))]
        error, arm, joint = max(errors)
        if error <= 0.01:
            return None
        return (f"arm positions changed while planning: {arm} J{joint}, "
                f"start={initial[arm][joint - 1]:.5f}, "
                f"actual={current[arm][joint - 1]:.5f}, change={error:.5f} rad")

    def prepare_route(self, goal):
        for attempt in range(2):
            self.feedback(goal, "waiting_for_stationary")
            initial = self.wait_for_stationary(goal)
            self.feedback(goal, "planning")
            points = self.plan(goal, initial)
            drift = self.start_drift(initial, self.snapshot())
            if drift is None:
                return points, initial
            if attempt == 0:
                self.driver.get_logger().warn(f"{drift}; waiting for rest and replanning once")
        raise RuntimeError(drift)

    def cancel(self, _goal):
        return CancelResponse.ACCEPT

    def check(self, goal):
        if self.stopped.is_set() or goal.is_cancel_requested:
            raise RuntimeError("MIPO carry cancelled")
        if not self.mock and not self.driver.coordinate_manager.motion_allowed("r"):
            raise RuntimeError("right-arm coordinate motion gate closed")

    def feedback(self, goal, phase):
        goal.publish_feedback(MipoCarry.Feedback(stage=phase))

    def plan(self, goal, arms):
        request_id = uuid.uuid4().hex
        request = {"type": "plan", "request_id": request_id, "timeout_ms": 12000,
                   "scene_id": self.scene, "joints_rad": arms,
                   "via": [{"joints_rad": self.targets[0]}],
                   "target": {"joints_rad": self.targets[1]}}
        with self.connect(self.profile["ws_url"], open_timeout=1, close_timeout=0.3) as client:
            self.check(goal)
            client.send(json.dumps(request, allow_nan=False))
            deadline = time.monotonic() + 12.5
            while time.monotonic() < deadline:
                self.check(goal)
                try:
                    response = json.loads(client.recv(timeout=0.1))
                    break
                except TimeoutError:
                    continue
            else:
                raise RuntimeError("MIPO WebSocket planning timeout")
        self.check(goal)
        if response.get("request_id") != request_id or response.get("scene_id", self.scene) != self.scene:
            raise RuntimeError("MIPO response does not match the request")
        if response["status"] != "ok":
            raise RuntimeError(f"MIPO {response.get('code')}: {response.get('message', '')}")
        if not self.mock and response.get("virtual_only") is not False:
            raise RuntimeError("MIPO trajectory requires a hardware planning profile")
        return self.trajectory(response["trajectory"], arms["r"])

    def trajectory(self, response, start):
        if response["joint_names"] != [f"r_joint_{j}" for j in range(1, 7)]:
            raise ValueError("unexpected MIPO joint order")
        points = [(float(p["time_from_start_s"]), six(p["positions"])) for p in response["points"]]
        if not 2 <= len(points) <= 4000 or points[0][0] != 0 or not 0 < points[-1][0] <= 60:
            raise ValueError("invalid MIPO trajectory length or duration")
        expected = [start, *self.targets]
        anchors = [0, *response["target_times_s"]]
        if len(anchors) != 3 or not 0 <= anchors[1] <= anchors[2] == points[-1][0]:
            raise ValueError("unexpected MIPO route anchors")
        for t, joints in zip(anchors, expected):
            anchored = next((p for timestamp, p in points if abs(timestamp - t) < 1e-9), None)
            if anchored is None or max_error(anchored, joints) > 0.0001:
                raise ValueError("MIPO trajectory missed a configured route anchor")
        for (ta, qa), (tb, qb) in zip(points, points[1:]):
            dt = tb - ta
            if not 0 < dt <= 0.021 or max_error(qa, qb) > self.max_joint_speed * dt + 1e-6:
                raise ValueError("MIPO command period or joint step exceeds the configured limit")
        return points

    def stop_if_owned(self):
        with self.command:
            if not self.execution.locked():
                return None
            self.stopped.set()
            if not self.owns_arm:
                return None
            try:
                status = self.driver.adapter.stop() if self.streaming and not self.mock else 0
            except Exception:
                status = -1
            self.locked_out |= status != 0
            return status

    def play(self, goal, points, initial):
        drift = self.start_drift(initial, self.snapshot())
        if drift is not None:
            raise RuntimeError(drift)
        start = time.monotonic()
        trace = getattr(self, "tracking_trace", None)
        if trace is not None:
            trace.update(start_monotonic_s=start, start_wall_ns=time.time_ns(), reference=points)
        times = [point[0] for point in points]
        last_sample = None
        for timestamp, joints in points:
            self.check(goal)
            wait = start + timestamp - time.monotonic()
            if wait > 0:
                self.stopped.wait(wait)
            with self.command:
                self.check(goal)
                if time.monotonic() - start - timestamp > 0.04:
                    raise RuntimeError("MIPO command missed its deadline")
                state = self.snapshot()
                if any(max_error(state[arm], initial[arm]) > 0.01 for arm in ("l", "m")):
                    raise RuntimeError("a neighbouring arm moved during carry")
                if not self.mock:
                    sample = self.snapshots["r"]
                    if sample.sampled_at != last_sample:
                        checking = self.tracking_check_enabled()
                        if trace is not None:
                            trace["samples"].append({
                                "sample_time_s": sample.sampled_at - start,
                                "received_time_s": sample.received_at - start,
                                "checked_time_s": time.monotonic() - start,
                                "actual_rad": sample.positions,
                                "phase": "trajectory",
                                "tracking_error_check_enabled": checking,
                            })
                        if checking:
                            check_tracking(sample, points, times, start, self.tracking_error_limit)
                        last_sample = sample.sampled_at
                    self.send_joints(joints, start, timestamp, trace, "trajectory")
        if self.mock:
            return
        self.feedback(goal, "holding_release_target")
        next_send = start + points[-1][0] + 0.02
        deadline = time.monotonic() + self.release_settle_timeout
        settled_stamp = None
        while time.monotonic() < deadline:
            self.check(goal)
            self.stopped.wait(max(0.0, min(next_send, deadline) - time.monotonic()))
            with self.command:
                self.check(goal)
                if time.monotonic() >= deadline:
                    break
                if time.monotonic() - next_send > 0.04:
                    raise RuntimeError("MIPO endpoint command missed its deadline")
                state = self.snapshot()
                if any(max_error(state[arm], initial[arm]) > 0.01 for arm in ("l", "m")):
                    raise RuntimeError("a neighbouring arm moved during carry")
                sample = self.snapshots["r"]
                if trace is not None and (not trace["samples"] or
                        sample.sampled_at - start > trace["samples"][-1]["sample_time_s"]):
                    trace["samples"].append({
                        "sample_time_s": sample.sampled_at - start,
                        "received_time_s": sample.received_at - start,
                        "checked_time_s": time.monotonic() - start,
                        "actual_rad": sample.positions,
                        "phase": "hold",
                    })
                if (sample.sampled_at >= start + points[-1][0] and
                        max_error(sample.positions, points[-1][1]) <= 0.008):
                    if settled_stamp is not None and sample.sampled_at - settled_stamp >= 0.08:
                        return
                    if settled_stamp is None:
                        settled_stamp = sample.sampled_at
                else:
                    settled_stamp = None
                self.send_joints(points[-1][1], start, next_send - start, trace, "hold")
                next_send += 0.02
        raise RuntimeError(f"right arm did not settle at the release point within {self.release_settle_timeout:g} s")

    def send_joints(self, joints, start, scheduled, trace, phase):
        # Caller holds self.command, including throughout endpoint holding.
        self.streaming = True
        sent_at = time.monotonic()
        status = self.driver.adapter.movej_canfd([math.degrees(j) for j in joints], False, 0, 0)
        if trace is not None:
            trace["commands"].append({
                "reference_time_s": scheduled, "sent_time_s": sent_at - start,
                "sdk_duration_s": time.monotonic() - sent_at, "sdk_status": status, "phase": phase,
            })
        if status != 0:
            raise RuntimeError(f"MIPO joint streaming returned SDK status {status}")

    def tracking_check_enabled(self):
        return self.driver.get_parameter("mipo_tracking_error_check_enabled").value

    def execute(self, goal):
        result = MipoCarry.Result()
        with self.command:
            if not self.execution.acquire(blocking=False):
                goal.abort()
                result.message = "another MIPO carry is active"
                return result
            self.stopped.clear()
        owned = False
        success = False
        trace = None
        self.tracking_trace = None
        if not self.mock and self.profile.get("tracking_log_dir"):
            trace = {"samples": [], "commands": [], "limit_rad": self.tracking_error_limit,
                     "tracking_error_check_enabled_at_start": self.tracking_check_enabled(),
                     "release_settle_timeout_s": self.release_settle_timeout,
                     "command_period_s": 0.02, "follow": False}
            self.tracking_trace = trace
        try:
            self.feedback(goal, "waiting_for_driver")
            deadline = time.monotonic() + 3
            while not owned:
                self.check(goal)
                if self.locked_out or time.monotonic() >= deadline:
                    raise RuntimeError("could not acquire right-arm control")
                with self.command:
                    self.check(goal)
                    owned = self.driver.arm_ownership.acquire("r")
                    self.owns_arm = owned
                if not owned:
                    self.stopped.wait(0.02)
            if not self.mock and self.driver.motion_coordinator.event_channel_recovery_required:
                raise RuntimeError("right-arm motion requires event channel recovery")
            points, initial = self.prepare_route(goal)
            self.feedback(goal, "mock_execution" if self.mock else "execution")
            self.play(goal, points, initial)
            self.check(goal)
            success = True
        except Exception as error:
            result.message = str(error)
        finally:
            with self.command:
                if self.streaming:
                    try:
                        self.locked_out |= self.driver.adapter.stop() != 0
                    except Exception:
                        self.locked_out = True
                self.streaming = False
                if owned and not self.locked_out:
                    self.driver.arm_ownership.release("r")
                self.owns_arm = False
                self.execution.release()
            if trace is not None:
                # Flush after stopping; disk I/O must not delay streaming commands.
                trace.update(success=success and not self.locked_out and not self.stopped.is_set()
                             and not goal.is_cancel_requested, error=result.message)
                try:
                    if trace.get("reference"):
                        ref = trace["reference"]
                        times = [p[0] for p in ref]
                        errors = [max_error(s["actual_rad"], reference_at(ref, times, s["sample_time_s"]))
                                  for s in trace["samples"] if s["sample_time_s"] >= 0]
                        trace["peak_tracking_error_rad"] = max(errors, default=0.0)
                        trace["tracking_limit_exceeded_samples"] = sum(e > self.tracking_error_limit for e in errors)
                        if trace["tracking_limit_exceeded_samples"]:
                            self.driver.get_logger().warn(
                                f"MIPO tracking threshold exceeded in {trace['tracking_limit_exceeded_samples']} samples; "
                                f"peak={trace['peak_tracking_error_rad']:.5f} rad, "
                                f"error_check_enabled={self.tracking_check_enabled()}")
                    directory = Path(self.profile["tracking_log_dir"])
                    directory.mkdir(parents=True, exist_ok=True)
                    destination = directory / f"carry-{time.time_ns()}.json"
                    destination.write_text(json.dumps(trace, allow_nan=False))
                    self.driver.get_logger().info(f"MIPO tracking trace saved: {destination}")
                except Exception as error:
                    self.driver.get_logger().warn(f"could not save MIPO tracking trace: {error}")
        if self.locked_out:
            result.message = "MIPO SDK stop failed. Right-arm ownership remains locked."
        elif success and not self.stopped.is_set() and not goal.is_cancel_requested:
            result.success = True
            result.message = "MIPO carry completed"
            goal.succeed()
            return result
        if goal.is_cancel_requested:
            goal.canceled()
        else:
            goal.abort()
        return result
