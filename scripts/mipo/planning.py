import math
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
    MoveItErrorCodes, RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetPositionIK, GetStateValidity
from scipy.interpolate import PPoly
from shape_msgs.msg import SolidPrimitive

from mipo import build_quintic_spline, mipo_optimizer
from model import ARMS, GROUP, JOINTS, TCP


class PlanningError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def vector(value, size):
    if not isinstance(value, list) or len(value) != size or any(
        type(item) not in (float, int) or not math.isfinite(item) for item in value
    ):
        raise PlanningError("invalid_request", f"expected {size} finite numbers")
    return np.array(value, dtype=float)


def box(dimensions):
    return SolidPrimitive(type=SolidPrimitive.BOX, dimensions=dimensions)


def pose(position, orientation=(0.0, 0.0, 0.0, 1.0)):
    message = Pose()
    message.position.x, message.position.y, message.position.z = map(float, position)
    message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w = map(float, orientation)
    return message


def collision_box(object_id, frame, center, dimensions):
    obj = CollisionObject(id=object_id, operation=CollisionObject.ADD)
    obj.header.frame_id = frame
    obj.pose.orientation.w = 1.0
    obj.primitives = [box(dimensions)]
    obj.primitive_poses = [pose(center)]
    return obj


def simplify(points, tolerance=0.02):
    points = np.asarray(points)
    keep = [0, len(points) - 1]
    spans = [(0, len(points) - 1)]
    while spans:
        first, last = spans.pop()
        if last <= first + 1:
            continue
        delta = points[last] - points[first]
        offsets = points[first + 1:last] - points[first]
        denominator = delta @ delta
        fraction = np.clip(offsets @ delta / denominator, 0, 1) if denominator else np.zeros(len(offsets))
        errors = np.linalg.norm(offsets - fraction[:, None] * delta, axis=1)
        peak = int(np.argmax(errors))
        if errors[peak] > tolerance:
            index = first + 1 + peak
            keep.append(index)
            spans.extend([(first, index), (index, last)])
    return points[sorted(keep)]


def extrema(spline, knots):
    bounds = np.empty((4, 2, 6))
    for joint in range(6):
        polynomial = PPoly.from_spline((spline.t, spline.c[:, joint], spline.k))
        for derivative in range(4):
            critical = polynomial.derivative(derivative + 1).roots(extrapolate=False)
            critical = critical[np.isfinite(critical) & (critical > 0) & (critical < knots[-1])]
            values = polynomial.derivative(derivative)(np.concatenate([knots, critical]))
            bounds[derivative, :, joint] = [min(values), max(values)]
    return bounds


class Planner:
    def __init__(self, node, scene, joint_bounds):
        self.node = node
        self.scene = scene
        self.joint_bounds = joint_bounds
        self.limits = np.array([scene[key] for key in ("velocity", "acceleration", "jerk")])
        self.motion = node.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.ik = node.create_client(GetPositionIK, "/compute_ik")
        self.validity = node.create_client(GetStateValidity, "/check_state_validity")
        self.apply = node.create_client(ApplyPlanningScene, "/apply_planning_scene")

    def initialize(self):
        for client in (self.motion, self.ik, self.validity, self.apply):
            if not client.wait_for_service(timeout_sec=25.0):
                raise RuntimeError(f"MoveIt service unavailable: {client.srv_name}")
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects = [
            collision_box(item["id"], "world", item["center"], item["size"])
            for item in self.scene["obstacles"]
        ]
        if not self.call(self.apply, request, 3.0).success:
            raise RuntimeError("could not initialize the planning scene")

    def call(self, client, request, timeout):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            client.remove_pending_request(future)
            raise PlanningError("moveit_timeout", f"{client.srv_name} timed out")
        return future.result()

    def robot_state(self, arms):
        state = RobotState(is_diff=False)
        state.joint_state.name = [name for arm in ARMS for name in JOINTS[arm]]
        state.joint_state.position = [float(q) for arm in ARMS for q in arms[arm]]
        payload = self.scene.get("payload")
        if payload is not None:
            obj = collision_box(payload["id"], TCP, payload["center_tcp"], payload["size"])
            state.attached_collision_objects = [
                AttachedCollisionObject(link_name=TCP, object=obj, touch_links=[TCP]),
            ]
        return state

    def check_bounds(self, arm, values):
        lo, hi = np.array([self.joint_bounds[name] for name in JOINTS[arm]]).T
        if np.any(values < lo) or np.any(values > hi):
            raise PlanningError("joint_limit", f"{arm} joint positions outside the URDF limits")

    def is_valid(self, arms):
        request = GetStateValidity.Request(group_name=GROUP, robot_state=self.robot_state(arms))
        response = self.call(self.validity, request, 1.0)
        contacts = [(c.contact_body_1, c.contact_body_2) for c in response.contacts]
        return response.valid, contacts

    def goal_constraints(self, message, arms, check):
        target = message.get("target")
        if not isinstance(target, dict):
            raise PlanningError("invalid_request", "target must specify a world TCP pose or a virtual joint goal")
        if set(target) == {"joints_rad"}:
            values = vector(target["joints_rad"], 6)
        else:
            if set(target) != {"position_m", "quaternion_xyzw"}:
                raise PlanningError("invalid_request", "target pose requires position_m and quaternion_xyzw")
            xyz = vector(target["position_m"], 3)
            quaternion = vector(target["quaternion_xyzw"], 4)
            if abs(np.linalg.norm(quaternion) - 1) > 1e-3:
                raise PlanningError("invalid_request", "target quaternion must have unit norm")
            request = GetPositionIK.Request()
            ik = request.ik_request
            ik.group_name, ik.ik_link_name = GROUP, TCP
            ik.avoid_collisions = True
            ik.timeout = Duration(nanosec=50_000_000)
            ik.pose_stamped.header.frame_id = "world"
            ik.pose_stamped.pose = pose(xyz, quaternion)
            start = arms["r"]
            lo, hi = np.array([self.joint_bounds[name] for name in JOINTS["r"]]).T
            candidates = []
            for shift in (0.0, -0.10, 0.10, 0.0):
                check()
                seed = start.copy()
                seed[0] = np.clip(seed[0] + shift, lo[0], hi[0])
                ik.robot_state = self.robot_state({**arms, "r": seed})
                result = self.call(self.ik, request, 1.0)
                if result.error_code.val != MoveItErrorCodes.SUCCESS:
                    continue
                solved = dict(zip(result.solution.joint_state.name, result.solution.joint_state.position))
                candidate = np.array([solved[name] for name in JOINTS["r"]])
                nearest = start + (candidate - start + np.pi) % (2 * np.pi) - np.pi
                candidate = np.where((nearest >= lo) & (nearest <= hi), nearest, candidate)
                candidates.append(candidate)
            if not candidates:
                raise PlanningError("ik_failure", "MoveIt found no collision-free seeded IK solution")
            values = min(candidates, key=lambda candidate: np.linalg.norm(candidate - start))
        self.check_bounds("r", values)
        return Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(q), tolerance_above=0.0001,
                            tolerance_below=0.0001, weight=1.0)
            for name, q in zip(JOINTS["r"], values)
        ])

    def plan_leg(self, target, arms, check):
        goal = self.goal_constraints({"target": target}, arms, check)
        desired = np.array([item.position for item in goal.joint_constraints])
        valid, contacts = self.is_valid({**arms, "r": desired})
        if not valid:
            raise PlanningError("goal_collision", f"requested goal collides: {contacts[:4]}")
        if np.allclose(desired, arms["r"], atol=1e-8, rtol=0):
            return np.array([desired]), 0.0
        check()
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name, motion.pipeline_id, motion.planner_id = GROUP, "ompl", "RRTConnect"
        motion.allowed_planning_time = 3.0
        motion.num_planning_attempts = 1
        motion.start_state = self.robot_state(arms)
        motion.goal_constraints = [goal]
        planned = self.call(self.motion, request, 5.0).motion_plan_response
        check()
        if planned.error_code.val != MoveItErrorCodes.SUCCESS:
            raise PlanningError("ompl_failure", f"MoveIt error {planned.error_code.val}")
        trajectory = planned.trajectory.joint_trajectory
        order = [trajectory.joint_names.index(name) for name in JOINTS["r"]]
        points = np.array([[point.positions[index] for index in order] for point in trajectory.points])
        if len(points) < 2 or not np.allclose(points[0], arms["r"], atol=1e-5, rtol=0):
            raise PlanningError("invalid_path", "planner path must begin at the requested start state")
        points = points[np.r_[True, np.any(np.abs(np.diff(points, axis=0)) > 1e-8, axis=1)]]
        # MoveIt samples within the goal tolerance. Preserve the recorded point itself.
        points[0], points[-1] = arms["r"], desired
        return points, planned.planning_time

    def plan(self, message, check):
        started = time.monotonic()
        if message.get("scene_id") != self.scene["name"]:
            raise PlanningError("scene_mismatch", "requested scene does not match the deployed scene")
        joints = message.get("joints_rad")
        if not isinstance(joints, dict) or set(joints) != set(ARMS):
            raise PlanningError("invalid_request", "joints_rad must contain l, m and r snapshots")
        arms = {arm: vector(joints[arm], 6) for arm in ARMS}
        for arm, values in arms.items():
            self.check_bounds(arm, values)
        via = message.get("via", [])
        if not isinstance(via, list) or len(via) > 1:
            raise PlanningError("invalid_request", "via accepts at most one intermediate target")
        check()
        valid, contacts = self.is_valid(arms)
        if not valid:
            raise PlanningError("start_collision", f"requested start collides: {contacts[:4]}")
        waypoints = [arms["r"]]
        anchors = []
        ompl_s = 0.0
        raw_count = 1
        if via:
            # Recorded carry route: one spline interpolates all required configurations.
            # Optimize its knot times together, without independent OMPL legs or stops.
            for target in [via[0], message.get("target")]:
                check()
                constraints = self.goal_constraints({"target": target}, {**arms, "r": waypoints[-1]}, check)
                desired = np.array([item.position for item in constraints.joint_constraints])
                if not np.allclose(desired, waypoints[-1], atol=1e-8, rtol=0):
                    waypoints.append(desired)
                anchors.append(len(waypoints) - 1)
            raw_count = len(waypoints)
            path_method = "single_waypoint_spline"
        else:
            points, ompl_s = self.plan_leg(message.get("target"), arms, check)
            raw_count = len(points)
            if len(points) > 1:
                waypoints.extend(simplify(points)[1:])
            anchors.append(len(waypoints) - 1)
            path_method = "ompl"
        if len(waypoints) < 2:
            raise PlanningError("no_motion", "all targets already reached")
        waypoints = np.asarray(waypoints)
        if len(waypoints) > 24:
            raise PlanningError("complex_path", "path exceeds the virtual optimizer waypoint budget")

        optimization_start = time.monotonic()
        intervals, _ = mipo_optimizer(waypoints, self.limits, check, pop_size=16, max_iter=12)
        spline, knots = build_quintic_spline(intervals, waypoints)
        measured = extrema(spline, knots)
        scale = max(float(np.max((np.max(np.abs(measured[order]), axis=0) / self.limits[order - 1])
                                 ** (1.0 / order))) for order in (1, 2, 3))
        if scale > 1:
            spline, knots = build_quintic_spline(intervals * scale * 1.01, waypoints)
            measured = extrema(spline, knots)
        peaks = np.max(np.abs(measured[1:]), axis=1)
        if np.any(peaks > self.limits + 1e-8):
            raise PlanningError("derivative_limit", "final spline exceeds a derivative bound")
        for limit in measured[0]:
            self.check_bounds("r", limit)
        optimized = time.monotonic()

        seconds = float(knots[-1])
        resolution = min(0.05, 0.02 / max(float(np.max(peaks[0])), 1e-6))
        validation_times = np.unique(np.r_[knots, np.linspace(0, seconds, math.ceil(seconds / resolution) + 1)])
        for timestamp, sample in zip(validation_times, spline(validation_times)):
            check()
            valid, contacts = self.is_valid({**arms, "r": sample})
            if not valid:
                raise PlanningError("trajectory_collision", f"spline at {timestamp:.3f} s collides: {contacts[:4]}")
        check()
        output_knots = np.unique(np.r_[0.0, knots[anchors]])
        times = np.concatenate([
            np.linspace(left, right, math.ceil((right - left) * 50) + 1)[:-1]
            for left, right in zip(output_knots, output_knots[1:])
        ] + [[seconds]])
        timed_points = [
            {"time_from_start_s": float(t), "positions": q.tolist(), "velocities": v.tolist(),
             "accelerations": a.tolist()}
            for t, q, v, a in zip(times, spline(times), spline(times, nu=1), spline(times, nu=2))
        ]
        return {
            "scene_id": self.scene["name"], "virtual_only": self.scene.get("virtual_only", True),
            "trajectory": {"joint_names": JOINTS["r"], "points": timed_points,
                           "target_times_s": knots[anchors].tolist()},
            "metrics": {"path_method": path_method, "duration_s": seconds,
                        "raw_waypoints": raw_count, "mipo_waypoints": len(waypoints),
                        "collision_samples": len(validation_times), "derivative_peaks": peaks.tolist(),
                        "ompl_s": ompl_s, "mipo_s": optimized - optimization_start,
                        "total_s": time.monotonic() - started},
        }
