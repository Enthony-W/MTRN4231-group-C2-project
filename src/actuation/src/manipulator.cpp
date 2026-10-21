#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "custom_interfaces/action/manipulate.hpp"
#include "custom_interfaces/srv/set_magnet.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

constexpr int WAIT_TIME{2};
constexpr double MAX_CARTESIAN_STEP{0.005};

class Manipulator : public rclcpp::Node
{
public:
  using Manipulate = custom_interfaces::action::Manipulate;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Manipulate>;
  using MoveGroup = moveit::planning_interface::MoveGroupInterface;

  explicit Manipulator()
  : Node(
      "manipulator", 
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    action_server_ = rclcpp_action::create_server<Manipulate>(
      this, "manipulate",
      std::bind(&Manipulator::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&Manipulator::handle_cancel, this, std::placeholders::_1),
      std::bind(&Manipulator::handle_accepted, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "Manipulator action server created; waiting for MoveIt initialisation");

    magnet_client_ = create_client<custom_interfaces::srv::SetMagnet>("/set_magnet");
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

  ~Manipulator() override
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
  rclcpp::Client<custom_interfaces::srv::SetMagnet>::SharedPtr magnet_client_;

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

    if (!std::isfinite(goal->retract_dist) || goal->retract_dist < 0.0F) {
      RCLCPP_WARN(get_logger(), "Invalid retract_dist");
      return rclcpp_action::GoalResponse::REJECT;
    }

    if ((goal->operation == Manipulate::Goal::MOVE_PICK ||
        goal->operation == Manipulate::Goal::MOVE_PLACE) &&
        goal->retract_dist <= 0.0F) {
      RCLCPP_WARN(get_logger(), "MOVE_PICK and MOVE_PLACE require retract_dist > 0");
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

    const auto goal = goal_handle->get_goal();

    auto finish = [this]() {
      busy_.store(false);
    };

    auto cancelled = [this, &goal_handle]() {
      return goal_handle->is_canceling() || cancel_requested_.load();
    };

    auto publish_stage = [&](const std::string & stage, float progress) {
      feedback->current_stage = stage;
      feedback->progress = progress;
      goal_handle->publish_feedback(feedback);
    };

    // Finishes the action with the correct terminal state
    auto stop_action = [&](const std::string & message) {
      result->success = false;
      result->message = message;

      if (cancelled()) {
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);
      }

      finish();
    };

    try {
      if (cancelled()) {
        stop_action("Goal cancelled before execution");
        return;
      }

      publish_stage("VALIDATING", 0.05F);

      auto target = goal->target_pose;

      // Normalises the target quaternion
      auto & q = target.pose.orientation;
      const double q_norm = std::sqrt(
        q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);

      if (!std::isfinite(q_norm) || q_norm < 1e-6) {
        stop_action("Invalid target quaternion");
        return;
      }

      q.x /= q_norm;
      q.y /= q_norm;
      q.z /= q_norm;
      q.w /= q_norm;

      // Ensures that MoveIt gets Cartesian waypoints in the target frame
      move_group_->setPoseReferenceFrame(target.header.frame_id);

      const auto operation = goal->operation;
      const bool is_pick =
        operation == Manipulate::Goal::MOVE_PICK;
      const bool is_place =
        operation == Manipulate::Goal::MOVE_PLACE;
      const bool is_pure_move =
        operation == Manipulate::Goal::PURE_MOVE;

      std::string error;

      // PURE_MOVE: magnet is deactivated throughout the motion, no retract cycle
      if (is_pure_move) {
        publish_stage("MAGNET_OFF", 0.1F);

        if (!set_magnet_strength(0.0F)) {
          stop_action("Failed to confirm magnet OFF");
          return;
        }

        if (cancelled()) {
          stop_action("Goal cancelled before pose planning");
          return;
        }

        publish_stage("PLANNING", 0.2F);

        if (!move_to_pose(target, error)) {
          stop_action(error);
          return;
        }

        if (cancelled()) {
          stop_action("PURE_MOVE cancelled during motion");
          return;
        }

        result->success = true;
        result->message = "PURE_MOVE completed; magnet set to 0%";
        publish_stage("COMPLETED", 1.0F);
        goal_handle->succeed(result);
        move_group_->clearPoseTargets();
        finish();
        return;
      }

      if (!is_pick && !is_place) {
        stop_action("Unknown operation");
        return;
      }

      // MOVE_PLACE: energises magnet before moving to the target, then performs retract cycle
      if (is_place) {
        publish_stage("MAGNET_ON", 0.1F);

        if (!set_magnet_strength(100.0F)) {
          stop_action("Failed to confirm magnet at 100%");
          return;
        }
      }

      if (cancelled()) {
        stop_action("Goal cancelled before approach");
        return;
      }

      // Calculates the approach pose behind the target
      geometry_msgs::msg::PoseStamped approach = target;
      approach.pose = calculate_approach_pose(
        target.pose, static_cast<double>(goal->retract_dist));

      publish_stage("APPROACH_PLANNING", 0.2F);

      if (!move_to_pose(approach, error)) {
        stop_action("Approach failed: " + error);
        return;
      }

      if (cancelled()) {
        stop_action("Goal cancelled at approach pose");
        return;
      }

      // Moves in a straight line from approach to target
      publish_stage("LINEAR_APPROACH", 0.4F);

      if (!move_cartesian(target.pose, error)) {
        stop_action("Linear approach failed: " + error);
        return;
      }

      if (cancelled()) {
        stop_action("Goal cancelled at target pose");
        return;
      }

      // Changes magnet state
      if (is_pick) {
        publish_stage("MAGNET_ON", 0.6F);

        if (!set_magnet_strength(100.0F)) {
          stop_action(
            "Reached target, but failed to confirm magnet at 100%");
          return;
        }
      } else {
        publish_stage("MAGNET_OFF", 0.6F);

        if (!set_magnet_strength(0.0F)) {
          stop_action(
            "Reached target, but failed to confirm magnet at 0%");
          return;
        }
      }

      if (cancelled()) {
        stop_action("Goal cancelled before retract");
        return;
      }

      // Retracts in a straight line back to the approach pose
      publish_stage("LINEAR_RETRACT", 0.8F);

      if (!move_cartesian(approach.pose, error)) {
        stop_action("Linear retract failed: " + error);
        return;
      }

      if (cancelled()) {
        stop_action("Goal cancelled during retract");
        return;
      }

      result->success = true;
      result->message = is_pick
        ? "MOVE_PICK completed successfully"
        : "MOVE_PLACE completed successfully";

      publish_stage("COMPLETED", 1.0F);
      goal_handle->succeed(result);

      move_group_->clearPoseTargets();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Manipulation exception: %s", e.what());

      result->success = false;
      result->message = std::string("Exception: ") + e.what();

      if (goal_handle->is_canceling()) {
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);
      }
    }

    finish();
  }

  // Generates optimised non-Cartesian motion
  bool move_to_pose(
    const geometry_msgs::msg::PoseStamped & target,
    std::string & error)
  {
    move_group_->setStartStateToCurrentState();
    move_group_->clearPoseTargets();

    if (!move_group_->setPoseTarget(target)) {
      error = "MoveIt rejected the pose target";
      return false;
    }

    MoveGroup::Plan plan;
    const bool planned = static_cast<bool>(move_group_->plan(plan));

    if (!planned) {
      error = "MoveIt failed to plan to the pose";
      move_group_->clearPoseTargets();
      return false;
    }

    if (cancel_requested_.load()) {
      error = "Motion cancelled before trajectory execution";
      move_group_->clearPoseTargets();
      return false;
    }

    const bool executed = static_cast<bool>(move_group_->execute(plan));
    move_group_->clearPoseTargets();

    if (!executed) {
      error = "MoveIt failed to execute the pose plan";
      return false;
    }

    return true;
  }

  // Generates straight-line Cartesian movement
  bool move_cartesian(
    const geometry_msgs::msg::Pose & waypoint,
    std::string & error)
  {
    move_group_->setStartStateToCurrentState();

    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(waypoint);

    moveit_msgs::msg::RobotTrajectory trajectory;

    const double fraction = move_group_->computeCartesianPath(
      waypoints, MAX_CARTESIAN_STEP, 0.0, trajectory);

    if (fraction < 0.999) {
      error = "Cartesian path incomplete; fraction = " +
        std::to_string(fraction);
      return false;
    }

    if (cancel_requested_.load()) {
      error = "Cartesian motion cancelled before trajectory execution";
      return false;
    }

    const bool executed =
      static_cast<bool>(move_group_->execute(trajectory));

    if (!executed) {
      error = "Cartesian trajectory execution failed";
      return false;
    }

    return true;
  }

  // Generates the pose to act as a waypoint prior to any linear retraction cycle
  geometry_msgs::msg::Pose calculate_approach_pose(
    const geometry_msgs::msg::Pose & target,
    double retract_dist)
  {
    geometry_msgs::msg::Pose approach = target;

    const auto & q = target.orientation;

    // Defines the local +z axis of the end effector, expressed in the pose frame
    const double zx = 2.0 * (q.x * q.z + q.w * q.y);
    const double zy = 2.0 * (q.y * q.z - q.w * q.x);
    const double zz = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);

    // Determines the approach pose
    approach.position.x -= retract_dist * zx;
    approach.position.y -= retract_dist * zy;
    approach.position.z -= retract_dist * zz;

    return approach;
  }

  bool set_magnet_strength(float strength_percent)
  {
    using SetMagnet = custom_interfaces::srv::SetMagnet;

    if (!magnet_client_->wait_for_service(std::chrono::seconds(WAIT_TIME))) {
      RCLCPP_ERROR(get_logger(), "Service /set_magnet unavailable");
      return false;
    }

    auto request = std::make_shared<SetMagnet::Request>();
    request->strength_percent = strength_percent;

    auto future = magnet_client_->async_send_request(request);

    if (future.wait_for(std::chrono::seconds(WAIT_TIME)) !=
        std::future_status::ready) {
      RCLCPP_ERROR(get_logger(), "Timed out waiting for /set_magnet");
      return false;
    }

    const auto response = future.get();

    if (!response->success) {
      RCLCPP_ERROR(
        get_logger(), "Magnet service reported failure at %.1f%%",
        static_cast<double>(strength_percent));
      return false;
    }

    RCLCPP_INFO(
      get_logger(), "Magnet service acknowledged %.1f%%",
      static_cast<double>(strength_percent));

    return true;
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<Manipulator>();

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);

  // MoveGroupInterface needs ROS callbacks to be serviced while it discovers 
  // the robot description and connects to MoveIt
  std::thread spin_thread([&executor]() {
    executor.spin();
  });

  try {
    node->initialise_move_group();
    RCLCPP_INFO(node->get_logger(), "Manipulator ready to accept goals");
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