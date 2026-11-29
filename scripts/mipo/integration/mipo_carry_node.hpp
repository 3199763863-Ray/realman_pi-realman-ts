#pragma once

#include <chrono>
#include <future>
#include <memory>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <realman_msgs/action/mipo_carry.hpp>

#include "realman_bt/move_j_node.hpp"

namespace realman_bt {

class MipoCarryNode : public bt_core::ActionNode {
 public:
  using bt_core::ActionNode::ActionNode;
  static bt_core::PortsList providedPorts() {
    return bt_core::makePorts(
        bt_core::InputPort<bool>("dry_run", "true", "Validate without sending a carry goal"));
  }

  bt_core::NodeStatus start() {
    if (getInput<bool>("dry_run").value_or(true)) return bt_core::NodeStatus::SUCCESS;
    if (!client_) {
      auto node = blackboard()->get<rclcpp::Node*>(kRosNodeBlackboardKey).value_or(nullptr);
      if (!node) {
        setFailureReason("MIPO carry requires the behavior tree ROS node");
        return bt_core::NodeStatus::FAILURE;
      }
      client_ = rclcpp_action::create_client<Action>(
          node->get_node_base_interface(), node->get_node_graph_interface(),
          node->get_node_logging_interface(), node->get_node_waitables_interface(), "/r/mipo_carry");
      discovery_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    }
    if (!client_->action_server_is_ready()) {
      if (std::chrono::steady_clock::now() < discovery_deadline_) return bt_core::NodeStatus::RUNNING;
      setFailureReason("MIPO carry action is unavailable");
      return bt_core::NodeStatus::FAILURE;
    }
    pending_ = std::make_shared<Pending>();
    auto options = Client::SendGoalOptions();
    auto pending = pending_;
    std::weak_ptr<Client> weak_client = client_;
    options.goal_response_callback = [pending, weak_client](Handle::SharedPtr goal) {
      std::lock_guard<std::mutex> lock(pending->mutex);
      pending->goal = goal;
      if (pending->halted && goal) {
        if (auto client = weak_client.lock()) client->async_cancel_goal(goal);
      }
      if (pending->halted) pending->keep_alive.reset();
    };
    goal_ = client_->async_send_goal(Action::Goal{}, options);
    result_ = {};
    return bt_core::NodeStatus::RUNNING;
  }

  bt_core::NodeStatus tick() override {
    try {
      return client_ && goal_.valid() ? pollResult() : start();
    } catch (const std::exception& error) {
      setFailureReason(error.what());
      return bt_core::NodeStatus::FAILURE;
    }
  }

  bt_core::NodeStatus pollResult() {
    using namespace std::chrono_literals;
    if (!result_.valid()) {
      if (goal_.wait_for(0ms) != std::future_status::ready) return bt_core::NodeStatus::RUNNING;
      auto handle = goal_.get();
      if (!handle) {
        setFailureReason("MIPO carry goal rejected");
        return bt_core::NodeStatus::FAILURE;
      }
      result_ = client_->async_get_result(handle);
    }
    if (result_.wait_for(0ms) != std::future_status::ready) return bt_core::NodeStatus::RUNNING;
    auto result = result_.get();
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result && result.result->success) {
      return bt_core::NodeStatus::SUCCESS;
    }
    setFailureReason(result.result ? result.result->message : "MIPO carry failed");
    return bt_core::NodeStatus::FAILURE;
  }

  void halt() override {
    if (pending_) {
      std::lock_guard<std::mutex> lock(pending_->mutex);
      pending_->halted = true;
      if (pending_->goal && client_ &&
          (!result_.valid() || result_.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready)) {
        (void)client_->async_cancel_goal(pending_->goal);
      } else if (!pending_->goal && goal_.valid() &&
                 goal_.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
        pending_->keep_alive = client_;
      }
    }
    pending_.reset();
    client_.reset();
    goal_ = {};
    result_ = {};
    bt_core::ActionNode::halt();
  }

 private:
  using Action = realman_msgs::action::MipoCarry;
  using Client = rclcpp_action::Client<Action>;
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  struct Pending {
    std::mutex mutex;
    bool halted{false};
    Handle::SharedPtr goal;
    Client::SharedPtr keep_alive;
  };
  Client::SharedPtr client_;
  std::chrono::steady_clock::time_point discovery_deadline_;
  std::shared_ptr<Pending> pending_;
  std::shared_future<Handle::SharedPtr> goal_;
  std::shared_future<Handle::WrappedResult> result_;
};

}  // namespace realman_bt
