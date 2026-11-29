"""Exercise the compiled BT leaf and driver action over the real planner WebSocket."""

import os
import json
from pathlib import Path
import math
import subprocess
import tempfile
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
from realman_robot_driver.mipo_carry import MipoCarryServer
from realman_robot_driver.motion_coordinator import ArmOwnership


class MockDriver(Node):
    mock_mode = True

    def __init__(self):
        super().__init__("mipo_mock_driver", namespace="/r")
        self.motion_callback_group = ReentrantCallbackGroup()
        self.arm_ownership = ArmOwnership()
        self.action = MipoCarryServer(self, "/overlay/integration/virtual_profile.yaml")
        self.owned_at = time.monotonic()
        assert self.arm_ownership.acquire("r")
        self.unblocked = False
        self.transport_ended = False
        self.trajectory = []
        self.open_count = 0
        self.gripper_position = 6000.0
        self.arm_publishers = {a: self.create_publisher(JointState, f"/{a}/joint_states", 10)
                               for a in ("l", "m", "r")}
        self.gripper = self.create_publisher(Float64, "/gripper_right/position", 10)
        self.open_service = self.create_service(Trigger, "/gripper_right/open", self.open_gripper)
        self.create_timer(0.05, self.publish_feedback)
        self.action.play = self.observe_playback

    def observe_playback(self, goal, points, initial):
        assert self.unblocked and self.arm_ownership.is_busy("r")
        self.trajectory = points
        MipoCarryServer.play(self.action, goal, points, initial)
        self.transport_ended = True

    def open_gripper(self, _request, response):
        self.open_count += 1
        response.success = self.transport_ended and not self.arm_ownership.is_busy("r")
        if response.success:
            self.gripper_position = 0.0
        return response

    def publish_feedback(self):
        if not self.unblocked and time.monotonic() - self.owned_at > 1.5:
            self.unblocked = True
            self.arm_ownership.release("r")
        for arm, publisher in self.arm_publishers.items():
            msg = JointState()
            msg.name = [f"joint_{joint}" for joint in range(1, 7)]
            # Right arm is the historical 2026-11-04 grasp-end sample.
            msg.position = list(map(math.radians, [27.81, 80.48, 46.07, 3.71, 49.65, 8.44])) if arm == "r" else [0.0] * 6
            msg.header.stamp = self.get_clock().now().to_msg()
            publisher.publish(msg)
        self.gripper.publish(Float64(data=self.gripper_position))


def main():
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1" and os.environ.get("ROS_DOMAIN_ID") == "109"
    rclpy.init()
    node = MockDriver()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    with tempfile.TemporaryDirectory() as directory:
        tree = Path(directory) / "smoke.xml"
        tree.write_text("""<root main_tree_to_execute="Smoke">
  <BehaviorTree ID="Smoke">
    <Sequence>
      <WhileGraspHeld arm_id="r" dry_run="false">
        <MipoCarry dry_run="false"/>
      </WhileGraspHeld>
      <GripperReady arm_id="r" dry_run="false"/>
    </Sequence>
  </BehaviorTree>
</root>
""")
        # Discover the arm and gripper samples before the first tree tick.
        start = time.monotonic()
        while time.monotonic() - start < 0.5:
            executor.spin_once(timeout_sec=0.05)
        bt = subprocess.Popen(["/overlay/install/realman_bt/lib/realman_bt/realman_bt_executor",
                               "--ros-args", "-p", f"tree_file:={tree}",
                               "-p", f"runtime_snapshot_file:={directory}/runtime.json"])
        try:
            deadline = time.monotonic() + 55
            while bt.poll() is None and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
            if bt.poll() != 0:
                snapshot = Path(directory) / "runtime.json"
                if snapshot.exists():
                    print(json.loads(snapshot.read_text()).get("failure_reason"), flush=True)
                raise AssertionError(f"BT exit code: {bt.poll()}")
            assert node.transport_ended and node.open_count == 1
            print(f"PASS BT → WebSocket → timed mock carry → mock release, {len(node.trajectory)} samples")
        finally:
            if bt.poll() is None:
                bt.terminate()
                bt.wait(timeout=5)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
