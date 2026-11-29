"""Apply the integration to a fresh copy of the running RealMan image's sources."""

import re
import shutil
import sys
from pathlib import Path

root = Path(sys.argv[1])
assets = Path(__file__).resolve().parent
bt = root / "src/behavior/realman_bt"
driver = root / "src/driver/realman_robot_driver/realman_robot_driver"
messages = root / "src/driver/realman_msgs"


def replace(path, old, new):
    content = path.read_text()
    if content.count(old) != 1:
        raise RuntimeError(f"{path}: patch anchor missing or ambiguous")
    path.write_text(content.replace(old, new))


shutil.copy(assets / "MipoCarry.action", messages / "action")
shutil.copy(assets / "mipo_carry_node.hpp", bt / "include/realman_bt")
shutil.copy(assets / "mipo_carry.py", driver)
replace(messages / "CMakeLists.txt", '  "action/ExecuteMotion.action"',
        '  "action/ExecuteMotion.action"\n  "action/MipoCarry.action"')
executor = bt / "src/realman_bt_executor_node.cpp"
replace(executor, '#include "realman_bt/realman_bt_executor_node.hpp"',
        '#include "realman_bt/realman_bt_executor_node.hpp"\n#include "realman_bt/mipo_carry_node.hpp"')
replace(executor, '  factory_.registerNodeType<MoveJNode>("MoveJ");',
        '  factory_.registerNodeType<MoveJNode>("MoveJ");\n'
        '  factory_.registerNodeType<MipoCarryNode>("MipoCarry");')

policy = bt / "src/policy_run_node.cpp"
replace(policy, '      bt_core::InputPort<std::string>("task", "place",',
        '      bt_core::InputPort<bool>("carry_acquires_motion", "false",'
        ' "Carry waits for driver ownership after successful stop calls"),\n'
        '      bt_core::InputPort<std::string>("task", "place",')
replace(policy, '  writeTraceRow("stopping", now, false);',
        '  writeTraceRow("stopping", now, false);\n'
        '  const bool direct_handoff = getInput<bool>("carry_acquires_motion").value_or(false);\n'
        '  const auto fail_handoff = [this]() {\n'
        '    pending_.succeeded = false;\n'
        '    pending_.fault = true;\n'
        '    pending_.outcome = AttemptOutcome::kFault;\n'
        '    pending_.reason = "policy stop was not confirmed before MIPO handoff";\n'
        '  };')
replace(policy, '      if (!stop_call_) {\n        recordPolicyEvent',
        '      if (!stop_call_) {\n'
        '        if (direct_handoff && pending_.succeeded) fail_handoff();\n'
        '        recordPolicyEvent')
replace(policy, '    if (stop_call_->done || timed_out) {',
        '    if (stop_call_->done || timed_out) {\n'
        '      if (direct_handoff && pending_.succeeded && (!stop_call_->done || !stop_call_->success))'
        ' fail_handoff();')
replace(policy, '  if (std::chrono::duration<double>(now - release_started_).count() < config_->router_release_sec) {',
        '  if (!(direct_handoff && pending_.succeeded) &&\n'
        '      std::chrono::duration<double>(now - release_started_).count() < config_->router_release_sec) {')

node = driver / "realman_driver_node.py"
replace(node, 'import math\n', 'import math\nimport os\n')
replace(node, '        self.cartesian_velocity_action_server = ActionServer(',
        '        self.mipo_carry = None\n'
        '        if self.arm_id == "r" and os.getenv("REALMAN_MIPO_PROFILE"):\n'
        '            from .mipo_carry import MipoCarryServer\n\n'
        '            self.mipo_carry = MipoCarryServer(self, os.environ["REALMAN_MIPO_PROFILE"])\n'
        '        self.cartesian_velocity_action_server = ActionServer(')
replace(node, '        pose_status = self.pose_session.fast_stop_if_owned()\n',
        '        mipo = getattr(self, "mipo_carry", None)\n'
        '        if mipo is not None:\n'
        '            status = mipo.stop_if_owned()\n'
        '            if status is not None:\n'
        '                response.success = status == 0\n'
        '                response.message = f"MIPO stop status {status}"\n'
        '                return response\n'
        '        pose_status = self.pose_session.fast_stop_if_owned()\n')
replace(node, '        pose_shutdown_status = pose_session.shutdown() if pose_session is not None else 0',
        '        mipo = getattr(self, "mipo_carry", None)\n'
        '        if mipo is not None:\n'
        '            mipo.stop_if_owned()\n'
        '        pose_shutdown_status = pose_session.shutdown() if pose_session is not None else 0')
replace(node, '    def destroy_node(self) -> bool:\n',
        '    def destroy_node(self) -> bool:\n'
        '        mipo = getattr(self, "mipo_carry", None)\n'
        '        if mipo is not None:\n'
        '            mipo.stop_if_owned()\n'
        '            mipo.action.destroy()\n')
replace(node, '            node.pose_session.shutdown()',
        '            if node.mipo_carry is not None:\n'
        '                node.mipo_carry.stop_if_owned()\n'
        '            node.pose_session.shutdown()')

tree = (root / "control_pick.xml").read_text()
tree = tree.replace('task="pick" dry_run="{dry_run}"',
                    'task="pick" carry_acquires_motion="true" dry_run="{dry_run}"')
carry = re.compile(r"                          <!-- The policy stopped.*?"
                   r"                      </RetryUnlessFault>\n(?=                      <GripperReady name=\"pick_release\")",
                   re.DOTALL)
tree, count = carry.subn(
    '                        </Sequence>\n'
    '                      </RetryUnlessFault>\n'
    '                      <WhileGraspHeld name="pick_carry" arm_id="r" dry_run="{dry_run}">\n'
    '                        <MipoCarry name="mipo_route_to_release" dry_run="{dry_run}"/>\n'
    '                      </WhileGraspHeld>\n', tree)
if count != 1:
    raise RuntimeError("could not uniquely locate the working tree's fixed carry branch")
(root / "control_pick_mipo.xml").write_text(tree)
