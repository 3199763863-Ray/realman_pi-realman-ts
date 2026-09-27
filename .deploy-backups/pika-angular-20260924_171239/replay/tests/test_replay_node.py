"""Observable replay lifecycle contracts; no test starts a ROS context or graph."""

from collections import deque
from dataclasses import replace
import importlib
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistStamped
import pytest
from rclpy.logging import get_logger
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from realman_msgs.msg import InputModeState
from realman_msgs.srv import SelectFrame
from std_msgs.msg import Float32, String

from pika_realman_replay.bag_reader import BagRecord
from pika_realman_replay.config import load_config


@pytest.fixture
def api():
    class LazyAPI:
        def __getattr__(self, attribute):
            name = "pika_realman_replay.replay_node"
            assert importlib.util.find_spec(name) is not None, "ROS safety lifecycle is not implemented"
            return getattr(importlib.import_module(name), attribute)
    return LazyAPI()


@pytest.fixture
def config():
    path = Path(__file__).resolve().parents[1] / "config/replay.yaml"
    return replace(load_config(path), preflight_timeout_sec=0.06, cleanup_timeout_sec=0.18)


def coordinate(arm, name="pikabase", **changes):
    payload = {
        "type": "coordinate_state", "arm": arm, "motion_allowed": True,
        "current_work": name, "matched": True, "work_matched": True,
        "api2_status": 0, "message": "verified",
        "work": {"name": name, "frame_id": f"{arm}/work/{name}",
                 "xyz_m": [0.0, 0.0, 0.0], "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0]},
    }
    payload.update(changes)
    return String(data=json.dumps(payload))


def mode(active="pikavelocity", phase=InputModeState.ACTIVE):
    return InputModeState(requested_mode=active, selected_mode=active,
                          active_mode=active, phase=phase, request_id=1,
                          epoch=1, detail="test mode state")


class Clock:
    def __init__(self, events):
        self.time = 0.0
        self.events = events
        self.stamp_count = 0
        self.stamps = deque()

    def monotonic(self):
        return self.time

    def sleep(self, seconds):
        assert seconds > 0.0
        self.events.append(("sleep", seconds, self.time))
        self.time += seconds

    def stamp(self):
        self.stamp_count += 1
        return self.stamps.popleft() if self.stamps else Time(sec=100, nanosec=self.stamp_count)


class Publisher:
    def __init__(self, topic, events, clock):
        self.topic = topic
        self.events = events
        self.clock = clock
        self.count = 1
        self.messages = []
        self.error = None

    def get_subscription_count(self):
        return self.count

    def publish(self, message):
        self.events.append(("publish", self.topic, message, self.clock.time))
        if self.error:
            raise self.error
        self.messages.append(message)


class Future:
    def __init__(self, response, *, hang=False, error=None):
        self.response, self.hang, self.error = response, hang, error
        self.cancelled = False

    def done(self):
        return self.cancelled or not self.hang

    def result(self):
        if self.error:
            raise self.error
        return self.response

    def cancel(self):
        self.cancelled = True


class Client:
    def __init__(self, arm, harness):
        self.arm, self.harness = arm, harness
        self.ready = True
        self.plans = deque()
        self.futures = []
        self.removed = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        assert isinstance(request, SelectFrame.Request)
        h = self.harness
        h.events.append(("select", self.arm, request.name, h.clock.time))
        plan = self.plans.popleft() if self.plans else {}
        if "dispatch_error" in plan:
            raise plan["dispatch_error"]
        response = SelectFrame.Response(
            success=plan.get("success", True), api2_status=plan.get("api2_status", 0),
            active_name=plan.get("active_name", request.name), message=plan.get("message", "selected"))
        future = Future(response, hang=plan.get("hang", False), error=plan.get("error"))
        self.futures.append(future)
        if plan.get("state", True):
            state = plan.get("state_message", coordinate(self.arm, request.name))
            h.callbacks.append(lambda: h.node.on_coordinate_state(self.arm, state))
        if "callback" in plan:
            h.callbacks.append(plan["callback"])
        return future

    def remove_pending_request(self, future):
        self.removed.append(future)


class Harness:
    def __init__(self, api, config, *, grippers=True):
        self.events, self.callbacks = [], deque()
        self.spin_calls = 0
        self.clock = Clock(self.events)
        self.velocity = {arm: Publisher(f"/pika/{arm}/cartesian_velocity", self.events, self.clock)
                         for arm in ("l", "r")}
        self.grippers = {arm: Publisher(f"/pika/{arm}/gripper_percentage", self.events, self.clock)
                         for arm in ("l", "r")} if grippers else {}
        self.clients = {arm: Client(arm, self) for arm in ("l", "r")}
        self.node = api.ReplayLifecycle(
            config, replay_grippers=grippers, velocity_publishers=self.velocity,
            gripper_publishers=self.grippers, coordinate_clients=self.clients,
            stamp=self.clock.stamp, monotonic=self.clock.monotonic,
            sleep=self.clock.sleep, spin_once=self.spin_once)
        self.node.on_input_mode_state(mode())
        for arm in ("l", "r"):
            self.node.on_coordinate_state(arm, coordinate(arm, "cell"))

    def spin_once(self, timeout_sec=0.0):
        self.spin_calls += 1
        if self.callbacks:
            self.callbacks.popleft()()
            return True
        return False

    def queue_callbacks(self, *callbacks):
        """Queue observable subscription deliveries for lifecycle seam tests."""
        self.callbacks.extend(callbacks)

    def ready(self):
        self.node.wait_for_read_only_preflight()
        self.node.select_pikabase()
        return self

    @property
    def selections(self):
        return [(event[1], event[2]) for event in self.events if event[0] == "select"]


def test_preflight_observes_ready_graph_without_commands_or_coordinate_changes(api, config):
    """Break: a dry preflight calls SelectFrame or emits a command."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    assert h.node.mode_active
    assert h.node.velocity_subscription_counts == {"l": 1, "r": 1}
    assert h.events == []
    assert h.node.selected_arms == ()


@pytest.mark.parametrize("missing", ["mode", "l_service", "r_service", "l_velocity",
                                     "r_velocity", "l_gripper", "r_gripper"])
def test_preflight_times_out_with_exact_missing_graph_name_without_mutation(api, config, missing, capfd):
    """Break: any missing mode, service, or command consumer permits selection."""
    h = Harness(api, config)
    if missing == "mode":
        h.node.on_input_mode_state(mode("keyboard"))
        expected = "/realman_bt_executor/input_mode_state"
    else:
        arm, resource = missing.split("_")
        if resource == "service":
            h.clients[arm].ready = False
            expected = f"/{arm}/coordinates/select_work"
        else:
            publishers = h.velocity if resource == "velocity" else h.grippers
            publishers[arm].count = 0
            expected = publishers[arm].topic
    with pytest.raises(api.ReplaySafetyError, match=expected):
        h.node.wait_for_read_only_preflight()
    assert h.clock.time == pytest.approx(0.06)
    assert h.selections == []
    assert all(not publisher.messages for publisher in [*h.velocity.values(), *h.grippers.values()])
    output = capfd.readouterr()
    assert expected in output.err + output.out


def test_preflight_spins_until_mode_and_subscribers_arrive(api, config):
    """Break: preflight only samples once and rejects ordinary graph discovery."""
    h = Harness(api, config)
    h.node.on_input_mode_state(mode(phase=InputModeState.SWITCHING))
    h.velocity["r"].count = 0
    h.callbacks.extend([lambda: h.node.on_input_mode_state(mode()),
                        lambda: setattr(h.velocity["r"], "count", 1)])
    h.node.wait_for_read_only_preflight()
    assert h.node.mode_active
    assert h.node.velocity_subscription_counts == {"l": 1, "r": 1}
    assert h.selections == []


def test_disabled_grippers_require_no_gripper_publishers_or_subscribers(api, config):
    """Break: --no-grippers still requires a gripper graph resource."""
    h = Harness(api, config, grippers=False)
    h.node.wait_for_read_only_preflight()
    assert h.events == []


def test_unreceived_or_malformed_mode_is_never_active(api, config):
    """Break: a missing or malformed state inherits an earlier ACTIVE decision."""
    h = Harness(api, config)
    h.node.on_input_mode_state(None)
    assert not h.node.mode_active
    with pytest.raises(api.ReplaySafetyError, match="input_mode_state"):
        h.node.wait_for_read_only_preflight()


def test_configured_non_ingress_command_topic_is_rejected_before_resource_use(api, config):
    """Break: a reviewed YAML edit bypasses the external Pika command boundary."""
    arms = dict(config.arms)
    arms["l"] = replace(arms["l"], velocity_topic="/l/cartesian_velocity/command")
    with pytest.raises(ValueError, match="/pika/l/cartesian_velocity"):
        Harness(api, replace(config, arms=arms))


def test_selection_requires_completed_preflight_and_rechecks_current_graph(api, config):
    """Break: selection bypasses preflight or uses readiness cached before mode loss."""
    h = Harness(api, config)
    with pytest.raises(api.ReplaySafetyError, match="preflight"):
        h.node.select_pikabase()
    h.node.wait_for_read_only_preflight()
    h.node.on_input_mode_state(mode("keyboard"))
    with pytest.raises(api.ReplaySafetyError, match="input_mode_state"):
        h.node.select_pikabase()
    assert h.selections == []


def test_selection_verifies_both_arms_before_allowing_runtime(api, config):
    """Break: runtime permits a single arm or an unverified coordinate selection."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    with pytest.raises(api.ReplaySafetyError, match="selected"):
        h.node.require_runtime_safe()
    h.node.select_pikabase()
    h.node.require_runtime_safe()
    assert h.selections == [("l", "pikabase"), ("r", "pikabase")]
    assert h.node.selected_arms == ("l", "r")


@pytest.mark.parametrize("plan", [
    {"success": False, "active_name": "cell", "state": False},
    {"api2_status": 5, "active_name": "pikabase", "state": False},
    {"active_name": "other", "state": False},
    {"error": RuntimeError("response failed"), "state": False},
])
def test_selection_rejects_failed_status_wrong_active_name_and_response_errors(api, config, plan):
    """Break: success alone, zero status alone, or a thrown future permits replay."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["l"].plans.append(plan)
    with pytest.raises(api.ReplaySafetyError, match="/l/coordinates/select_work"):
        h.node.select_pikabase()
    assert h.selections == [("l", "pikabase")]
    assert not h.velocity["l"].messages and not h.velocity["r"].messages


def test_selection_timeout_retains_ambiguous_arm_and_releases_pending_future(api, config):
    """Break: timed-out accepted requests lose restoration ownership or leak futures."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["l"].plans.append({"hang": True, "state": False})
    with pytest.raises(api.ReplaySafetyError, match="/l/coordinates/select_work.*timeout"):
        h.node.select_pikabase()
    assert h.clock.time == pytest.approx(0.06)
    assert h.node.selected_arms == ("l",)
    assert h.clients["l"].futures[0].cancelled
    assert h.clients["l"].removed == h.clients["l"].futures


def test_selection_cannot_verify_using_only_an_older_cached_state(api, config):
    """Break: a pre-request latched pikabase state confirms a new service operation."""
    h = Harness(api, config)
    h.node.on_coordinate_state("l", coordinate("l"))
    h.clients["l"].plans.append({"state": False})
    h.node.wait_for_read_only_preflight()
    with pytest.raises(api.ReplaySafetyError, match="/l/coordinates/state.*newer"):
        h.node.select_pikabase()
    assert h.node.selected_arms == ("l",)


def test_selection_accepts_new_state_received_while_service_is_outstanding(api, config):
    """Break: baseline captured after response discards the driver's operation state."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["l"].plans.append({
        "hang": True, "callback": lambda: setattr(h.clients["l"].futures[0], "hang", False)})
    h.node.select_pikabase()
    assert h.node.selected_arms == ("l", "r")


@pytest.mark.parametrize("state", [coordinate("r"), coordinate("l", motion_allowed=False),
                                   String(data="not json"), coordinate("l", "cell")])
def test_selection_requires_newer_valid_matching_coordinate_state(api, config, state):
    """Break: a newer malformed, cross-arm, unsafe, or wrong WORK state is accepted."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["l"].plans.append({"state_message": state})
    with pytest.raises(api.ReplaySafetyError, match="/l/coordinates/state"):
        h.node.select_pikabase()
    assert h.selections == [("l", "pikabase")]


def test_left_selection_stops_before_right_if_mode_changes_during_verification(api, config):
    """Break: the second coordinate service mutates after mode safety was lost."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["l"].plans.append({"callback": lambda: h.node.on_input_mode_state(mode("keyboard"))})
    with pytest.raises(api.ReplaySafetyError, match="input_mode_state"):
        h.node.select_pikabase()
    assert h.selections == [("l", "pikabase")]


@pytest.mark.parametrize("loss", ["mode", "coordinate", "malformed", "l_velocity", "r_velocity",
                                  "l_gripper", "r_gripper"])
def test_runtime_rechecks_live_state_and_subscribers_before_every_record(api, config, loss):
    """Break: a once-safe replay keeps publishing after a required condition is lost."""
    h = Harness(api, config).ready()
    if loss == "mode":
        h.node.on_input_mode_state(mode("keyboard"))
        expected = "input_mode_state"
    elif loss in ("coordinate", "malformed"):
        h.node.on_coordinate_state("r", coordinate("r", "cell") if loss == "coordinate"
                                   else String(data="{}"))
        expected = "/r/coordinates/state"
    else:
        arm, resource = loss.split("_")
        publisher = h.velocity[arm] if resource == "velocity" else h.grippers[arm]
        publisher.count = 0
        expected = publisher.topic
    before = h.clock.time
    with pytest.raises(api.ReplaySafetyError, match=expected):
        h.node.require_runtime_safe()
    assert h.clock.time == before
    assert not h.velocity["l"].messages and not h.velocity["r"].messages


def test_runtime_drains_one_ready_callback_before_its_safety_decision(api, config):
    """Break: queued mode loss is ignored when scheduled records have equal times."""
    h = Harness(api, config).ready()
    h.queue_callbacks(lambda: h.node.on_input_mode_state(mode("keyboard")))
    with pytest.raises(api.ReplaySafetyError, match="input_mode_state"):
        h.node.require_runtime_safe()


def test_runtime_drains_safe_coordinate_then_mode_loss_before_publication(api, config):
    """Break: a mode-loss callback behind a safe callback permits one command."""
    h = Harness(api, config).ready()
    h.queue_callbacks(
        lambda: h.node.on_coordinate_state("r", coordinate("r", "pikabase")),
        lambda: h.node.on_input_mode_state(mode("keyboard")),
    )
    with pytest.raises(api.ReplaySafetyError, match="input_mode_state"):
        h.node.publish_record(velocity_record())
    assert not h.velocity["l"].messages


def test_runtime_drains_mode_loss_behind_multiple_benign_callbacks(api, config):
    """Break: only one or two ready callbacks are drained before the safety decision."""
    h = Harness(api, config).ready()
    before_spins = h.spin_calls
    h.queue_callbacks(
        lambda: h.node.on_coordinate_state("l", coordinate("l", "pikabase")),
        lambda: h.node.on_coordinate_state("r", coordinate("r", "pikabase")),
        lambda: h.node.on_input_mode_state(mode("keyboard")),
    )
    with pytest.raises(api.ReplaySafetyError, match="input_mode_state"):
        h.node.require_runtime_safe()
    assert h.spin_calls - before_spins <= 4


def test_ready_drain_stops_on_no_callback_without_sleeping(api, config):
    """Break: draining blocks/sleeps or loops after the executor reports no callback."""
    h = Harness(api, config).ready()
    before_events = list(h.events)
    before_spins = h.spin_calls
    assert h.node.drain_ready_callbacks() == 0
    assert h.events == before_events
    assert h.spin_calls == before_spins + 1


def test_ready_drain_is_bounded_when_callbacks_are_continuously_ready(api, config):
    """Break: an unbounded ready queue loop can starve the scheduled record forever."""
    h = Harness(api, config).ready()
    before_spins = h.spin_calls
    h.queue_callbacks(*([lambda: h.node.on_coordinate_state("l", coordinate("l", "pikabase"))] * 100))
    with pytest.raises(api.ReplaySafetyError, match="ready callback drain limit"):
        h.node.require_runtime_safe()
    assert h.spin_calls - before_spins <= h.node.MAX_READY_DRAIN_CALLBACKS + 1


def velocity_record(arm="l", *, frame=None):
    message = TwistStamped()
    message.header.frame_id = frame or f"{arm}/base_link"
    message.header.stamp = Time(sec=3, nanosec=4)
    message.twist.linear.x, message.twist.linear.y = 3.0, 4.0
    message.twist.angular.z = -0.5
    return BagRecord(f"/pika/{arm}/cartesian_velocity", "geometry_msgs/msg/TwistStamped", 123, message)


def gripper_record(arm="l", value=0.375):
    return BagRecord(f"/pika/{arm}/gripper_percentage", "std_msgs/msg/Float32", 123, Float32(data=value))


@pytest.mark.parametrize("arm", ["l", "r"])
def test_publish_velocity_maps_limits_and_refreshes_without_mutating_record(api, config, arm):
    """Break: output retains recorded time/frame, exceeds limits, or corrupts source."""
    h = Harness(api, config).ready()
    record = velocity_record(arm)
    result = h.node.publish_record(record)
    message = h.velocity[arm].messages[0]
    assert message is not record.message
    assert message.header.frame_id == f"{arm}/work/pikabase"
    assert (message.header.stamp.sec, message.header.stamp.nanosec) == (100, 1)
    assert (message.twist.linear.x, message.twist.linear.y, message.twist.linear.z) == pytest.approx((0.6, 0.8, 0.0))
    assert message.twist.angular.z == -0.25
    assert result.linear_clamped and result.angular_clamped
    assert h.node.linear_clamp_count == 1 and h.node.angular_clamp_count == 1
    assert record.message.header.frame_id == f"{arm}/base_link"
    assert record.message.header.stamp.sec == 3
    assert record.message.twist.linear.x == 3.0


def test_publish_enforces_runtime_safety_itself_on_each_call(api, config):
    """Break: a scheduler forgetting a separate check can publish after mode loss."""
    h = Harness(api, config).ready()
    h.node.publish_record(velocity_record())
    h.node.on_input_mode_state(mode("keyboard"))
    with pytest.raises(api.ReplaySafetyError, match="input_mode_state"):
        h.node.publish_record(velocity_record())
    assert len(h.velocity["l"].messages) == 1


@pytest.mark.parametrize("stamp", [Time(), Time(sec=99, nanosec=999)])
def test_zero_or_regressing_ros_stamp_cannot_publish_velocity(api, config, stamp):
    """Break: replay emits stale control stamps after invalid or backward ROS time."""
    h = Harness(api, config).ready()
    h.node.publish_record(velocity_record())
    h.clock.stamps.append(stamp)
    with pytest.raises(api.ReplaySafetyError, match="stamp"):
        h.node.publish_record(velocity_record("r"))
    assert not h.velocity["r"].messages


@pytest.mark.parametrize("bad", ["frame", "nonfinite", "type", "topic"])
def test_invalid_velocity_or_unallowlisted_record_never_publishes(api, config, bad):
    """Break: publish boundary trusts a malformed record or allows an arbitrary topic."""
    h = Harness(api, config).ready()
    record = velocity_record()
    if bad == "frame":
        record.message.header.frame_id = "r/base_link"
    elif bad == "nonfinite":
        record.message.twist.linear.x = math.nan
    elif bad == "type":
        record = replace(record, type_name="std_msgs/msg/String")
    else:
        record = replace(record, topic="/l/cartesian_velocity/command")
    with pytest.raises((ValueError, api.ReplaySafetyError)):
        h.node.publish_record(record)
    assert all(not publisher.messages for publisher in h.velocity.values())


@pytest.mark.parametrize("arm", ["l", "r"])
@pytest.mark.parametrize("value", [0.0, 0.375, 1.0])
def test_gripper_publish_preserves_normalized_float_without_scaling(api, config, arm, value):
    """Break: replay multiplies percentages or changes valid boundary commands."""
    h = Harness(api, config).ready()
    h.node.publish_record(gripper_record(arm, value))
    assert isinstance(h.grippers[arm].messages[0], Float32)
    assert h.grippers[arm].messages[0].data == value
    assert h.clock.stamp_count == 0


@pytest.mark.parametrize("value", [-0.1, 1.1, math.nan, math.inf, -math.inf])
def test_invalid_gripper_values_fail_without_publication(api, config, value):
    """Break: invalid normalized gripper values escape runtime validation."""
    h = Harness(api, config).ready()
    with pytest.raises(ValueError, match="gripper"):
        h.node.publish_record(gripper_record(value=value))
    assert not h.grippers["l"].messages


def test_disabled_gripper_records_are_skipped_without_commands(api, config):
    """Break: disabled gripper records reach an output or need a gripper publisher."""
    h = Harness(api, config, grippers=False).ready()
    assert h.node.publish_record(gripper_record()) is None
    assert not [event for event in h.events if event[0] == "publish"]


def test_cleanup_stops_replay_zeroes_both_arms_waits_then_verifies_restore(api, config):
    """Break: restoration precedes fresh bilateral zero/watchdog or omits verification."""
    h = Harness(api, config).ready()
    h.node.publish_record(velocity_record())
    start = len(h.events)
    result = h.node.cleanup(reason="completed", normal_completion=True)
    events = h.events[start:]
    zeros = [event for event in events if event[0] == "publish"]
    assert [event[1] for event in zeros] == ["/pika/l/cartesian_velocity", "/pika/r/cartesian_velocity"]
    assert [event[2].header.frame_id for event in zeros] == ["l/work/pikabase", "r/work/pikabase"]
    assert [(event[2].header.stamp.sec, event[2].header.stamp.nanosec) for event in zeros] == [(100, 2), (100, 3)]
    for event in zeros:
        twist = event[2].twist
        assert (twist.linear.x, twist.linear.y, twist.linear.z,
                twist.angular.x, twist.angular.y, twist.angular.z) == (0.0,) * 6
    restores = [event for event in events if event[0] == "select"]
    assert [(event[1], event[2]) for event in restores] == [("l", "cell"), ("r", "cell")]
    assert restores[0][3] - zeros[-1][3] > 0.1
    assert isinstance(result, api.CleanupResult)
    assert result.success and result.reason == "completed"
    assert result.zero_publish_errors == () and result.restore_errors == ()
    assert h.node.scheduling_stopped
    assert all(not publisher.messages for publisher in h.grippers.values())
    with pytest.raises(api.ReplaySafetyError, match="stopped"):
        h.node.publish_record(velocity_record())


def test_partial_selection_rejection_restores_only_left_but_zeroes_both(api, config):
    """Break: right rejection forgets left restore or mutates a definitely untouched arm."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["r"].plans.append({"success": False, "active_name": "cell", "state": False})
    with pytest.raises(api.ReplaySafetyError):
        h.node.select_pikabase()
    result = h.node.cleanup(reason="right selection rejected", normal_completion=False)
    assert h.selections == [("l", "pikabase"), ("r", "pikabase"), ("l", "cell")]
    assert len(h.velocity["l"].messages) == len(h.velocity["r"].messages) == 1
    assert result.success is False
    assert result.restore_errors == ()


def test_cleanup_restores_arm_after_ambiguous_selection_timeout(api, config):
    """Break: an accepted request with lost response leaves possible pikabase active."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["l"].plans.append({"hang": True})
    with pytest.raises(api.ReplaySafetyError):
        h.node.select_pikabase()
    result = h.node.cleanup(reason="selection timeout", normal_completion=False)
    assert h.selections == [("l", "pikabase"), ("l", "cell")]
    assert not result.success and result.restore_errors == ()


def test_cleanup_continues_right_zero_and_restoration_after_left_zero_raises(api, config):
    """Break: one failed zero publication prevents the other arm's stop and restore."""
    h = Harness(api, config).ready()
    h.velocity["l"].error = RuntimeError("publisher failed")
    result = h.node.cleanup(reason="completed", normal_completion=True)
    assert len(h.velocity["r"].messages) == 1
    assert h.selections[-2:] == [("l", "cell"), ("r", "cell")]
    assert not result.success
    assert len(result.zero_publish_errors) == 1
    assert "/pika/l/cartesian_velocity" in result.zero_publish_errors[0]
    assert "publisher failed" in result.zero_publish_errors[0]


def test_cleanup_retries_transient_restore_rejections_then_reports_success(api, config):
    """Break: a temporary busy restore is abandoned instead of bounded retry."""
    h = Harness(api, config).ready()
    h.clients["l"].plans.extend([{"success": False, "active_name": "pikabase", "state": False}] * 2)
    result = h.node.cleanup(reason="completed", normal_completion=True)
    assert h.selections[2:] == [("l", "cell"), ("l", "cell"), ("l", "cell"), ("r", "cell")]
    assert result.success and not result.restore_errors


@pytest.mark.parametrize("failure", ["reject", "timeout", "stale", "invalid", "unavailable"])
def test_cleanup_restore_exhaustion_is_bounded_and_does_not_skip_other_arm(api, config, failure):
    """Break: restore hangs, trusts stale/invalid state, or masks a failed arm."""
    h = Harness(api, config).ready()
    plan = {"success": False, "active_name": "pikabase", "state": False}
    if failure == "timeout":
        plan = {"hang": True, "state": False}
    elif failure == "stale":
        h.node.on_coordinate_state("l", coordinate("l", "cell"))
        plan = {"state": False}
    elif failure == "invalid":
        plan = {"state_message": coordinate("l", "cell", motion_allowed=False)}
    elif failure == "unavailable":
        h.clients["l"].ready = False
    h.clients["l"].plans.extend([plan] * 10)
    before = h.clock.time
    result = h.node.cleanup(reason="completed", normal_completion=True)
    assert not result.success and len(result.restore_errors) == 1
    assert "/l/coordinates/" in result.restore_errors[0]
    assert "active=" in result.restore_errors[0]
    assert h.selections[-1] == ("r", "cell")
    assert sum(arm == "l" and name == "cell" for arm, name in h.selections) <= 3
    assert h.clock.time - before < 0.5


def test_cleanup_is_idempotent_and_preserves_original_failure_result(api, config):
    """Break: repeated cleanup publishes again or overwrites an earlier failure."""
    h = Harness(api, config).ready()
    first = h.node.cleanup(reason="mode changed", normal_completion=False)
    count = len(h.events)
    second = h.node.cleanup(reason="completed", normal_completion=True)
    assert second is first
    assert len(h.events) == count
    assert not second.success and second.reason == "mode changed"


class NodeBoundary:
    """The external ROS resource boundary; replay policy always remains real."""
    def __init__(self):
        self.created_publishers = []
        self.created_clients = []
        self.created_subscriptions = []
        self.events = []
        self.clock = Clock(self.events)
        self.callbacks = deque()
        self.node = None
        self.context = object()
        self.destroyed = 0
        self.fail_at = None

    def create_publisher(self, message_type, topic, qos):
        if topic == self.fail_at:
            raise RuntimeError("resource creation failed")
        publisher = Publisher(topic, self.events, self.clock)
        self.created_publishers.append((message_type, topic, qos, publisher))
        return publisher

    def create_client(self, service_type, name):
        client = Client(name.split("/")[1], self)
        self.created_clients.append((service_type, name, client))
        return client

    def create_subscription(self, message_type, topic, callback, qos):
        self.created_subscriptions.append((message_type, topic, callback, qos))
        return object()

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=self.clock.stamp))

    def get_logger(self):
        return get_logger("replay_adapter_test")

    def destroy_node(self):
        self.destroyed += 1


class ExecutorBoundary:
    def __init__(self, boundary):
        self.boundary = boundary
        self.nodes = []
        self.stopped = 0

    def add_node(self, node):
        self.nodes.append(node)

    def spin_once(self, timeout_sec=0.0):
        if self.boundary.callbacks:
            self.boundary.callbacks.popleft()()

    def shutdown(self):
        self.stopped += 1


def adapter(api, config, *, grippers=True, boundary=None):
    boundary = boundary or NodeBoundary()
    executor = ExecutorBoundary(boundary)
    node = api.ReplayNode(
        config, replay_grippers=grippers,
        node_factory=lambda name, **kwargs: boundary,
        executor_factory=lambda **kwargs: executor,
        monotonic=boundary.clock.monotonic, sleep=boundary.clock.sleep)
    boundary.node = node
    for message_type, topic, callback, qos in boundary.created_subscriptions:
        callback(mode() if message_type is InputModeState else coordinate(topic.split("/")[1], "cell"))
    return node, boundary, executor


@pytest.mark.parametrize("grippers", [True, False])
def test_adapter_creates_exact_ingress_and_state_resources_with_explicit_qos(api, config, grippers):
    """Break: adapter creates a forbidden command resource or incompatible/default QoS."""
    node, boundary, executor = adapter(api, config, grippers=grippers)
    pubs = boundary.created_publishers
    want = [(TwistStamped, "/pika/l/cartesian_velocity", 1),
            (TwistStamped, "/pika/r/cartesian_velocity", 1)]
    if grippers:
        want += [(Float32, "/pika/l/gripper_percentage", 10),
                 (Float32, "/pika/r/gripper_percentage", 10)]
    assert [(kind, topic, qos.depth) for kind, topic, qos, _ in pubs] == want
    for _, _, qos, _ in pubs:
        assert qos.history == QoSHistoryPolicy.KEEP_LAST
        assert qos.reliability == QoSReliabilityPolicy.RELIABLE
        assert qos.durability == QoSDurabilityPolicy.VOLATILE
    assert [(kind, topic) for kind, topic, _, _ in boundary.created_subscriptions] == [
        (InputModeState, "/realman_bt_executor/input_mode_state"),
        (String, "/l/coordinates/state"), (String, "/r/coordinates/state")]
    for _, _, _, qos in boundary.created_subscriptions:
        assert qos.depth == 1 and qos.history == QoSHistoryPolicy.KEEP_LAST
        assert qos.reliability == QoSReliabilityPolicy.RELIABLE
        assert qos.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
    assert [(kind, name) for kind, name, _ in boundary.created_clients] == [
        (SelectFrame, "/l/coordinates/select_work"), (SelectFrame, "/r/coordinates/select_work")]
    assert executor.nodes == [boundary]
    node.destroy_node()


def test_adapter_public_api_runs_lifecycle_and_owns_idempotent_resource_teardown(api, config):
    """Break: callers must reach into private ROS state to spin, replay, or release resources."""
    node, boundary, executor = adapter(api, config)
    node.wait_for_read_only_preflight()
    assert node.mode_active and node.velocity_subscription_counts == {"l": 1, "r": 1}
    node.select_pikabase()
    node.spin_once(timeout_sec=0.0)
    node.require_runtime_safe()
    node.publish_record(velocity_record())
    assert node.linear_clamp_count == node.angular_clamp_count == 1
    assert node.get_clock().now().to_msg().sec == 100
    assert node.get_logger() is not None
    result = node.cleanup(reason="completed", normal_completion=True)
    assert result.success
    node.destroy_node()
    node.destroy_node()
    assert boundary.destroyed == executor.stopped == 1


def test_adapter_spin_once_reports_processed_and_empty_ready_queue(api, config):
    """Break: the real adapter cannot tell a processed callback from an empty queue."""
    node, boundary, executor = adapter(api, config)
    assert node.spin_once(timeout_sec=0.0) is False
    callback = boundary.created_subscriptions[0][2]
    boundary.callbacks.append(lambda: callback(mode()))
    assert node.spin_once(timeout_sec=0.0) is True
    assert node.spin_once(timeout_sec=0.0) is False
    node.destroy_node()


def test_adapter_releases_partially_constructed_resources_on_error(api, config):
    """Break: partial constructor failure leaks a live DDS node or executor."""
    boundary = NodeBoundary()
    boundary.fail_at = "/pika/r/cartesian_velocity"
    executor = ExecutorBoundary(boundary)
    with pytest.raises(RuntimeError, match="resource creation failed"):
        api.ReplayNode(config, node_factory=lambda name, **kwargs: boundary,
                       executor_factory=lambda **kwargs: executor)
    assert boundary.destroyed == executor.stopped == 1


def test_import_and_injected_adapter_never_initialize_a_ros_context(api, config):
    """Break: importing replay or using an injected node initializes ROS as a side effect."""
    code = (
        "import rclpy; import pika_realman_replay.replay_node; "
        "assert not rclpy.ok(), 'module initialized ROS context'"
    )
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    import rclpy
    node, _, _ = adapter(api, config)
    assert not rclpy.ok()
    node.destroy_node()


@pytest.mark.parametrize("method", ["select_pikabase", "wait_for_read_only_preflight"])
def test_cleanup_is_terminal_even_when_selection_was_explicitly_rejected(api, config, method):
    """Break: a completed cleanup permits another selection after a rejected first attempt."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["l"].plans.append({"success": False, "active_name": "cell", "state": False})
    with pytest.raises(api.ReplaySafetyError):
        h.node.select_pikabase()
    h.node.cleanup(reason="selection rejected", normal_completion=False)
    before = list(h.events)
    with pytest.raises(api.ReplaySafetyError, match="stopped"):
        getattr(h.node, method)()
    assert h.events == before


def test_cleanup_checks_final_left_state_after_right_restoration(api, config):
    """Break: a left coordinate change during right restore is reported as success."""
    h = Harness(api, config).ready()
    h.clients["r"].plans.append({
        "callback": lambda: h.node.on_coordinate_state("l", coordinate("l", "pikabase"))})
    result = h.node.cleanup(reason="completed", normal_completion=True)
    assert not result.success
    assert any("/l/coordinates/state" in error and "pikabase" in error for error in result.restore_errors)


def test_runtime_failure_latches_stop_even_if_mode_recovers(api, config):
    """Break: a caller catching mode loss can resume the same replay before cleanup."""
    h = Harness(api, config).ready()
    h.node.on_input_mode_state(mode("keyboard"))
    with pytest.raises(api.ReplaySafetyError):
        h.node.require_runtime_safe()
    h.node.on_input_mode_state(mode())
    with pytest.raises(api.ReplaySafetyError, match="stopped"):
        h.node.publish_record(velocity_record())
    assert h.node.scheduling_stopped
    assert not h.velocity["l"].messages


@pytest.mark.parametrize("bad_stamp", [Time(), Time(sec=99)])
def test_cleanup_attempts_zeros_with_bad_ros_clock_but_reports_stamp_failure(api, config, bad_stamp):
    """Break: zero/regressed cleanup stamps produce a falsely successful exit."""
    h = Harness(api, config).ready()
    h.node.publish_record(velocity_record())
    h.clock.stamps.append(bad_stamp)
    result = h.node.cleanup(reason="completed", normal_completion=True)
    assert len(h.velocity["l"].messages) == 2 and len(h.velocity["r"].messages) == 1
    assert not result.success
    assert any("/pika/l/cartesian_velocity" in error and "stamp" in error for error in result.zero_publish_errors)
    assert h.selections[-2:] == [("l", "cell"), ("r", "cell")]


def test_adapter_disables_global_ros_remapping_before_creating_publishers(api, config):
    """Break: ROS command-line remapping bypasses the fixed external Pika ingress."""
    boundary = NodeBoundary()
    executor = ExecutorBoundary(boundary)
    factory_arguments = []
    def factory(name, **kwargs):
        factory_arguments.append((name, kwargs))
        return boundary
    node = api.ReplayNode(config, node_factory=factory, executor_factory=lambda **kwargs: executor)
    assert factory_arguments == [("pika_realman_replay", {"use_global_arguments": False})]
    node.destroy_node()


def test_selection_dispatch_exception_does_not_restore_an_unaccepted_arm(api, config):
    """Break: an RPC that never dispatched gives cleanup ownership of an untouched arm."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["l"].plans.append({"dispatch_error": RuntimeError("not dispatched")})
    with pytest.raises(api.ReplaySafetyError, match="not dispatched"):
        h.node.select_pikabase()
    result = h.node.cleanup(reason="not dispatched", normal_completion=False)
    assert h.node.selected_arms == ()
    assert h.selections == [("l", "pikabase")]
    assert not result.success


def test_shutdown_during_watchdog_still_outwaits_watchdog_and_reports_failure(api, config):
    """Break: executor shutdown skips the watchdog or produces false restore success."""
    h = Harness(api, config).ready()
    def failed_spin(timeout_sec=0.0):
        raise RuntimeError("ROS context shut down")
    h.node._spin = failed_spin
    before = h.clock.time
    result = h.node.cleanup(reason="ROS shutdown", normal_completion=False)
    assert h.clock.time - before > 0.1
    assert not result.success
    assert any("ROS context shut down" in error for error in result.restore_errors)
    assert h.selections.count(("l", "cell")) == h.selections.count(("r", "cell")) == 3
    assert h.node.cleanup(reason="again", normal_completion=True) is result


def test_failed_watchdog_wait_never_restores_coordinates_early(api, config):
    """Break: restoration proceeds when an interrupted wait never outlasted ownership."""
    h = Harness(api, config).ready()
    def failed_sleep(seconds):
        raise RuntimeError("clock wait failed")
    h.node._sleep = failed_sleep
    result = h.node.cleanup(reason="completed", normal_completion=True)
    assert not result.success
    assert any("watchdog wait incomplete" in error for error in result.restore_errors)
    assert h.selections == [("l", "pikabase"), ("r", "pikabase")]


@pytest.mark.parametrize("change", ["mode", "input_topic", "service", "state_topic", "gripper"])
def test_config_cannot_redirect_the_safety_graph_or_mode(api, config, change):
    """Break: a configurable endpoint permits replay outside the reviewed safety graph."""
    if change == "mode":
        config = replace(config, required_mode="keyboard")
    elif change == "input_topic":
        config = replace(config, input_mode_topic="/untrusted/mode")
    else:
        arms = dict(config.arms)
        key = {"service": "coordinate_service", "state_topic": "coordinate_state_topic",
               "gripper": "gripper_topic"}[change]
        arms["l"] = replace(arms["l"], **{key: "/untrusted/endpoint"})
        config = replace(config, arms=arms)
    with pytest.raises(ValueError):
        Harness(api, config)


def test_gripper_record_rejects_wrong_wire_type_and_wrong_message_class(api, config):
    """Break: topic matching alone lets a non-Float32 gripper payload reach output."""
    h = Harness(api, config).ready()
    for record in [replace(gripper_record(), type_name="std_msgs/msg/String"),
                   replace(gripper_record(), message=String(data="0.5"))]:
        with pytest.raises(ValueError, match="gripper"):
            h.node.publish_record(record)
    assert not h.grippers["l"].messages


def test_ambiguous_rejection_retains_arm_for_conservative_restoration(api, config):
    """Break: a rejection without a known active frame forgets possible coordinate mutation."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["l"].plans.append({"success": False, "active_name": "", "state": False})
    with pytest.raises(api.ReplaySafetyError):
        h.node.select_pikabase()
    assert h.node.selected_arms == ("l",)
    h.node.cleanup(reason="ambiguous rejection", normal_completion=False)
    assert h.selections == [("l", "pikabase"), ("l", "cell")]


def test_selection_future_exception_preserves_arm_for_cleanup(api, config):
    """Break: a response transport exception drops an accepted selection from recovery."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["l"].plans.append({"error": RuntimeError("response lost"), "state": False})
    with pytest.raises(api.ReplaySafetyError):
        h.node.select_pikabase()
    h.node.cleanup(reason="response lost", normal_completion=False)
    assert h.selections == [("l", "pikabase"), ("l", "cell")]


def test_cancelled_outstanding_selection_still_removes_client_request(api, config):
    """Break: already-cancelled outstanding futures remain retained by the ROS client."""
    h = Harness(api, config)
    h.node.wait_for_read_only_preflight()
    h.clients["l"].plans.append({"hang": True, "state": False,
                                "callback": lambda: h.clients["l"].futures[0].cancel()})
    with pytest.raises(api.ReplaySafetyError):
        h.node.select_pikabase()
    assert h.clients["l"].removed == h.clients["l"].futures


def test_cleanup_after_all_subscribers_and_mode_disappear_still_restores(api, config):
    """Break: cleanup reuses replay safety gates and skips recovery when consumers leave."""
    h = Harness(api, config).ready()
    h.node.on_input_mode_state(mode("keyboard"))
    for publisher in [*h.velocity.values(), *h.grippers.values()]:
        publisher.count = 0
    result = h.node.cleanup(reason="graph lost", normal_completion=False)
    assert not result.success
    assert result.zero_publish_errors == result.restore_errors == ()
    assert h.selections[-2:] == [("l", "cell"), ("r", "cell")]


def test_adapter_default_gripper_setting_and_executor_failure_release_node(api, config):
    """Break: omitted flag ignores config or executor construction failure leaks the node."""
    boundary = NodeBoundary()
    executor = ExecutorBoundary(boundary)
    node = api.ReplayNode(replace(config, default_replay_grippers=False),
                         node_factory=lambda name, **kwargs: boundary,
                         executor_factory=lambda **kwargs: executor)
    assert [topic for _, topic, _, _ in boundary.created_publishers] == [
        "/pika/l/cartesian_velocity", "/pika/r/cartesian_velocity"]
    node.destroy_node()
    boundary = NodeBoundary()
    def fail_executor(**kwargs):
        raise RuntimeError("executor unavailable")
    with pytest.raises(RuntimeError, match="executor unavailable"):
        api.ReplayNode(config, node_factory=lambda name, **kwargs: boundary,
                       executor_factory=fail_executor)
    assert boundary.destroyed == 1
