#include <atomic>
#include <cmath>
#include <functional>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "custom_interfaces/action/manipulate.hpp"
#include "moveit/move_group_interface/move_group_interface.h"

class ManipulatorServer : public rclcpp::Node
{
public:
  using Manipulate = custom_interfaces::action::Manipulate;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Manipulate>;
  using MoveGroup = moveit::planning_interface::MoveGroupInterface;

  explicit ManipulatorServer()
  : Node(
      "manipulator_server", 
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    action_server_ = rclcpp_action::create_server<Manipulate>(
      this, "manipulate",
      std::bind(&ManipulatorServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&ManipulatorServer::handle_cancel, this, std::placeholders::_1),
      std::bind(&ManipulatorServer::handle_accepted, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "Manipulator action server created; waiting for MoveIt initialisation");
  }

  void initialise_move_group()
  {
    RCLCPP_INFO(get_logger(), "Connecting to MoveIt...");

    // Uses standard planning group in the UR MoveIt configuration
    move_group_ = std::make_shared<MoveGroup>(
      shared_from_this(), "ur_manipulator");

    move_group_->setPlanningTime(5.0);
    move_group_->setMaxVelocityScalingFactor(0.1);
    move_group_->setMaxAccelerationScalingFactor(0.1);

    ready_.store(true);

    RCLCPP_INFO(
      get_logger(), "MoveIt interface initialised. Planning group: ur_manipulator");
  }

  ~ManipulatorServer() override
  {
    ready_.store(false);

    if (move_group_) {
      move_group_->stop();
    }

    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  rclcpp_action::Server<Manipulate>::SharedPtr action_server_;
  std::shared_ptr<MoveGroup> move_group_;

  std::atomic<bool> ready_{false};
  std::atomic<bool> busy_{false};
  std::atomic<bool> cancel_requested_{false};

  std::thread worker_;

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Manipulate::Goal> goal)
  {
    if (!ready_.load()) {
      RCLCPP_WARN(get_logger(), "MoveIt is not ready");
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal->operation != Manipulate::Goal::PURE_MOVE &&
        goal->operation != Manipulate::Goal::MOVE_PICK &&
        goal->operation != Manipulate::Goal::MOVE_PLACE)
    {
      RCLCPP_WARN(get_logger(), "Unknown operation");
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal->target_pose.header.frame_id.empty()) {
      RCLCPP_WARN(get_logger(), "Target pose has no frame_id");
      return rclcpp_action::GoalResponse::REJECT;
    }

    // Retract/approach motion to be implemented
    if (goal->retract_dist != 0) {
      RCLCPP_WARN(
        get_logger(),
        "Rejecting goal: retract_dist must be zero in this version");
      return rclcpp_action::GoalResponse::REJECT;
    }

    const auto & q = goal->target_pose.pose.orientation;
    const double q_norm = std::sqrt(
      q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);

    if (!std::isfinite(q_norm) || q_norm < 1e-6) {
      RCLCPP_WARN(get_logger(), "Invalid target orientation");
      return rclcpp_action::GoalResponse::REJECT;
    }

    const auto & p = goal->target_pose.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
        !std::isfinite(p.z)) {
      RCLCPP_WARN(get_logger(), "Target position is not finite");
      return rclcpp_action::GoalResponse::REJECT;
    }

    bool expected = false;
    if (!busy_.compare_exchange_strong(expected, true)) {
      RCLCPP_WARN(get_logger(), "Another manipulation goal is active");
      return rclcpp_action::GoalResponse::REJECT;
    }

    cancel_requested_.store(false);

    RCLCPP_INFO(
      get_logger(), "Accepted operation %u in frame '%s'",
      static_cast<unsigned int>(goal->operation),
      goal->target_pose.header.frame_id.c_str());

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandle>)
  {
    cancel_requested_.store(true);

    if (move_group_) {
      move_group_->stop();
    }

    RCLCPP_WARN(get_logger(), "Cancellation requested");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    // Joins a previously completed worker before reusing the threads
    if (worker_.joinable()) {
      worker_.join();
    }

    worker_ = std::thread(
      [this, goal_handle]() {
        execute(goal_handle);
      });
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    auto result = std::make_shared<Manipulate::Result>();
    auto feedback = std::make_shared<Manipulate::Feedback>();

    auto finish = [this]() {
      busy_.store(false);
    };

    try {
      if (goal_handle->is_canceling() || cancel_requested_.load()) {
        result->success = false;
        result->message = "Goal cancelled before planning";
        goal_handle->canceled(result);
        finish();
        return;
      }

      feedback->current_stage = "PLANNING";
      feedback->progress = 0.1F;
      goal_handle->publish_feedback(feedback);

      auto target = goal_handle->get_goal()->target_pose;

      // Normalises the quaternion before passing it to MoveIt
      auto & q = target.pose.orientation;
      const double q_norm = std::sqrt(
        q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);

      if (!std::isfinite(q_norm) || q_norm < 1e-6) {
        result->success = false;
        result->message = "Invalid target quaternion";
        goal_handle->abort(result);
        finish();
        return;
      }

      q.x /= q_norm;
      q.y /= q_norm;
      q.z /= q_norm;
      q.w /= q_norm;

      move_group_->setStartStateToCurrentState();
      move_group_->clearPoseTargets();

      if (!move_group_->setPoseTarget(target)) {
        result->success = false;
        result->message = "MoveIt rejected the pose target";
        goal_handle->abort(result);
        finish();
        return;
      }

      MoveGroup::Plan plan;
      const bool planned = static_cast<bool>(move_group_->plan(plan));

      if (goal_handle->is_canceling() || cancel_requested_.load()) {
        move_group_->stop();
        result->success = false;
        result->message = "Goal cancelled during planning";
        goal_handle->canceled(result);
        finish();
        return;
      }

      if (!planned) {
        result->success = false;
        result->message = "Planning failed; no trajectory was executed";
        goal_handle->abort(result);
        finish();
        return;
      }

      feedback->current_stage = "EXECUTING";
      feedback->progress = 0.5F;
      goal_handle->publish_feedback(feedback);

      // This call waits for execution to finish
      // The cancel callback calls stop() to request that MoveIt stop the current motion
      const bool executed = static_cast<bool>(move_group_->execute(plan));

      if (goal_handle->is_canceling() || cancel_requested_.load()) {
        result->success = false;
        result->message = "Motion cancelled or stopped";
        goal_handle->canceled(result);
      } else if (!executed) {
        result->success = false;
        result->message = "MoveIt trajectory execution failed";
        goal_handle->abort(result);
      } else {
        result->success = true;
        result->message = "Target pose reached successfully";

        feedback->current_stage = "COMPLETED";
        feedback->progress = 1.0F;
        goal_handle->publish_feedback(feedback);

        goal_handle->succeed(result);
      }

      move_group_->clearPoseTargets();
    } catch (const std::exception & e) {
      result->success = false;
      result->message = std::string("Exception: ") + e.what();

      if (goal_handle->is_canceling()) {
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);
      }

      RCLCPP_ERROR(get_logger(), "%s", e.what());
    }

    finish();
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ManipulatorServer>();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);

  // MoveGroupInterface needs ROS callbacks to be serviced while it discovers 
  // the robot description and connects to MoveIt
  std::thread spin_thread([&executor]() {
    executor.spin();
  });

  try {
    node->initialise_move_group();
    RCLCPP_INFO(node->get_logger(), "Manipulator server ready to accept goals");
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "MoveIt initialisation failed: %s", e.what());

    rclcpp::shutdown();
    executor.cancel();

    if (spin_thread.joinable()) {
      spin_thread.join();
    }

    return 1;
  }

  spin_thread.join();

  rclcpp::shutdown();
  return 0;
}