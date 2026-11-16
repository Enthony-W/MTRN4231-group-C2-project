#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstddef>
#include <condition_variable>
#include <cmath>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <string>
#include <stdexcept>
#include <thread>
#include <vector>
#include <mutex>
#include <utility>

#include <Eigen/Geometry>

#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "custom_interfaces/action/manipulate.hpp"
#include "custom_interfaces/srv/set_magnet.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit/planning_scene_interface/planning_scene_interface.h"
#include "moveit/robot_state/conversions.h"
#include "moveit/robot_state/robot_state.h"
#include "moveit_msgs/msg/collision_object.hpp"
#include "moveit_msgs/srv/get_state_validity.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometric_shapes/shape_operations.h"
#include "geometric_shapes/shape_messages.h"
#include "shape_msgs/msg/mesh.hpp"
#include "boost/variant/get.hpp"

/*
 * Global transfer planning assumptions:
 * - /observe_pose and /storage_bin_rack_pose are PoseStamped in frame "base".
 * - The storage-local offset is XYZ in metres followed by quaternion XYZW.
 * - The three cached waypoints are converted from the custom end-effector tip
 *   reference to tool0 using the same EE_OFFSET_Z as action targets.
 * - Pilz PTP is used for local MoveJ-like segments when that pipeline is loaded;
 *   waypoint access falls back to OMPL if PTP cannot produce a valid motion.
 */

// Defines path planning parameters
constexpr double MAX_PLAN_TIME{2.0};
constexpr int MAX_PLAN_ATTEMPT{5};
constexpr int MAX_PLAN_RETRIES{3};
constexpr double POSN_TOL{0.004};
constexpr double ORIENT_TOL{0.03};
// rad each joint may end from its target. MoveIt finishes the plan at a random
// point within this, so 0.04 (2.3 deg) left the tool up to ~5 cm off target
constexpr double JOINT_TOL{0.001};
// rad, used instead when the exact target configuration just touches an
// obstacle (home: upper arm at the edge of a safety box), so the arm keeps its
// shape and finishes up to this far from it rather than flipping
constexpr double JOINT_TOL_NEAR_OBSTACLE{0.04};
// Joint targets: IK solves compared to find the one nearest the current
// joints, and the time each solve may take (s)
constexpr int IK_SOLVES{20};
constexpr double IK_TIMEOUT{0.05};
constexpr std::size_t MAX_SAFE_IK_CANDIDATES{4};
// Tries the three lowest combined-rank IK pairs per directed edge.
constexpr std::size_t MAX_GLOBAL_IK_PAIRS_PER_EDGE{3};
constexpr int GLOBAL_CONNECT_FALLBACK_ATTEMPTS{1};
constexpr double VEL_FACTOR{0.1};
constexpr double ACCEL_FACTOR{0.1};
constexpr double MAX_CARTESIAN_STEP{0.005};

// Global transfers are deliberately planned more thoroughly than local moves.
// RRTstar is used for the cached paths; several candidate trajectories are
// generated and ranked with the application-specific cost below.
// Keep two independently sampled RRTstar plans for cost comparison, but
// halve their individual optimisation window.
constexpr double GLOBAL_PLAN_TIME{4.0};
constexpr int GLOBAL_PLAN_CANDIDATES{2};
constexpr double GLOBAL_WAYPOINT_RADIUS{0.20};
constexpr double POSE_REPLAN_POSITION_THRESHOLD{0.01};       // metres
constexpr double POSE_REPLAN_ORIENTATION_THRESHOLD{0.034906585}; // 2 degrees
constexpr double REPLAN_DEBOUNCE_SECONDS{0.30};
constexpr double PREPLAN_WAIT_WHEN_BUSY_SECONDS{0.10};

// Soft posture preferences, expressed in the base frame. These are starting
// values and should be tuned against the actual UR5e cell geometry.
constexpr double SOFT_ARM_HEIGHT_Z{0.75};
constexpr double ARM_HEIGHT_PENALTY_WEIGHT{35.0};
constexpr double ELBOW_SOFT_MIN_Z{0.16};
constexpr double ELBOW_HARD_MIN_Z{0.08};
constexpr double ELBOW_PENALTY_WEIGHT{250.0};
constexpr double WRIST_JOINT_WEIGHT{4.0};
constexpr double WRIST_DELTA_SQUARED_WEIGHT{2.0};
constexpr double PREPLANNED_START_TOLERANCE{0.05};

// Defines approximate workspace properties for safety plane exclusion zones
constexpr double XY_EXTENT{1.0};
constexpr double XY_PLANE_OFFSET{0.3};
constexpr double Z_MIN{-0.75};
constexpr double Z_MAX{1.25};
// Hard maximum height for all robot collision geometry, measured in base.
constexpr double HARD_ARM_HEIGHT_Z{0.90};
constexpr double SAFETY_CEILING_TOP{3.0};
constexpr double SAFETY_CEILING_XY_EXTENT{2.0};
constexpr double SAFETY_MARGIN{0.003};  // floor boxes: their top, above the table
constexpr double PLANE_MARGIN{0.10};    // keeps the whole arm 10 cm from the x/y
                                        // safety planes, clear of the robot's own
                                        // safety limits near them
constexpr double BASE_OPENING{0.10};

// Defines /set_magnet interaction parameters
constexpr int WAIT_TIME{2};

// Defines electromagnet end-effector tip offset from tool0 frame
constexpr double EE_OFFSET_Z{0.1};

class Manipulator : public rclcpp::Node
{
public:
  using Manipulate = custom_interfaces::action::Manipulate;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Manipulate>;
  using MoveGroup = moveit::planning_interface::MoveGroupInterface;

  explicit Manipulator() : Node(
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
    state_validity_client_ = create_client<moveit_msgs::srv::GetStateValidity>("/check_state_validity");
    magnet_strength_publisher_ = create_publisher<std_msgs::msg::Float32>("/magnet_strength", 10);

    // Continuously publishes the last acknowledged magnet strength at 10 Hz
    magnet_strength_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      [this]() {
        std_msgs::msg::Float32 strength_message;
        strength_message.data = current_magnet_strength_.load();
        magnet_strength_publisher_->publish(strength_message);
      });

    tray_pose_subscriber_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/tray_pose", rclcpp::QoS(10),
        std::bind(&Manipulator::tray_pose_callback, this, std::placeholders::_1));

    storage_bin_pose_subscriber_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/storage_bin_rack_pose", rclcpp::QoS(10),
        std::bind(&Manipulator::storage_bin_pose_callback, this, std::placeholders::_1));

    observe_pose_subscriber_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/observe_pose", rclcpp::QoS(10),
        std::bind(&Manipulator::observe_pose_callback, this, std::placeholders::_1));

    setup_workspace_guard();
  }

  void initialise_move_group()
  {
    RCLCPP_INFO(get_logger(), "Initialising electromagnet...");

    // Sets the electromagnet to zero on startup. The gripper bridge may still
    // be opening the Arduino (it resets on connect, ~3 s), so try a few times
    bool magnet_ok = false;
    for (int attempt = 1; attempt <= 8 && !magnet_ok && rclcpp::ok(); ++attempt) {
      magnet_ok = set_magnet_strength(0.0F);
      if (!magnet_ok) {
        RCLCPP_WARN(get_logger(), "Electromagnet not answering yet (attempt %d/8)", attempt);
      }
    }
    if (!magnet_ok) {
      throw std::runtime_error("Failed to initialise electromagnet to 0% strength");
    }

    RCLCPP_INFO(get_logger(), "Electromagnet initialised to 0%% strength");
    
    RCLCPP_INFO(get_logger(), "Connecting to MoveIt...");

    // Defines path planner settings, using OMPL and RRTConnect
    move_group_ = std::make_shared<MoveGroup>(shared_from_this(), "ur_manipulator");

    // Use the robot base link as the reference frame for PoseStamped targets.
    // This does not change MoveIt's model/root planning frame (reported by
    // getPlanningFrame()), which is determined by the URDF/SRDF configuration.
    move_group_->setPoseReferenceFrame("base");

    move_group_->setPlanningPipelineId("move_group");
    move_group_->setPlannerId("RRTConnectkConfigDefault");

    move_group_->setPlanningTime(MAX_PLAN_TIME);
    move_group_->setNumPlanningAttempts(MAX_PLAN_ATTEMPT);

    move_group_->setGoalPositionTolerance(POSN_TOL);
    move_group_->setGoalOrientationTolerance(ORIENT_TOL);
    move_group_->setGoalJointTolerance(JOINT_TOL);

    move_group_->setMaxVelocityScalingFactor(VEL_FACTOR);
    move_group_->setMaxAccelerationScalingFactor(ACCEL_FACTOR);
    move_group_->setStartStateToCurrentState();

    // The IK filter queries the live MoveIt planning scene.
    if (!state_validity_client_->wait_for_service(std::chrono::seconds(10))) {
      throw std::runtime_error("MoveIt /check_state_validity service is unavailable");
    }

    // Loads the static mesh geometry once
    {
      std::lock_guard<std::mutex> lock(collision_scene_mutex_);

      tray_mesh_ = load_collision_mesh(
        "package://visualisation/meshes/unsorted_tray.obj",
        0.001);

      storage_bin_mesh_ = load_collision_mesh(
        "package://visualisation/meshes/storage_bin_assembly.obj",
        0.001);

      collision_meshes_loaded_ = true;

      // Applies any poses received before mesh loading completed
      if (has_tray_pose_) {
        update_mesh_collision_object(
          "unsorted_tray",
          tray_mesh_,
          tray_pose_);
      }

      if (has_storage_bin_pose_) {
        update_mesh_collision_object(
          "storage_bin_rack",
          storage_bin_mesh_,
          storage_bin_pose_);
      }
    }

    // Existing safety-plane collision objects remain unchanged
    install_safety_collision_objects();

    RCLCPP_INFO(
      get_logger(), "Planning group: %s",
      move_group_->getName().c_str());

    RCLCPP_INFO(
      get_logger(), "Planning frame: %s",
      move_group_->getPlanningFrame().c_str());

    RCLCPP_INFO(
      get_logger(), "End-effector link: %s",
      move_group_->getEndEffectorLink().c_str());

    ready_.store(true);

    // The pre-planner starts immediately. If the pose publishers have not
    // supplied all required poses yet, it waits until they arrive. Action
    // requests remain available; until the cache is ready they use the existing
    // collision-aware online MoveIt planning path.
    start_replanning_worker();
    request_replanning();

    RCLCPP_INFO(
      get_logger(), "MoveIt interface initialised. Planning group: ur_manipulator");
  }

  ~Manipulator() override
  {
    ready_.store(false);
    shutdown_requested_.store(true);
    replan_cv_.notify_all();

    if (move_group_) {
      move_group_->stop();
    }

    if (replanning_worker_.joinable()) {
      replanning_worker_.join();
    }

    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  rclcpp_action::Server<Manipulate>::SharedPtr action_server_;
  std::shared_ptr<MoveGroup> move_group_;
  rclcpp::Client<custom_interfaces::srv::SetMagnet>::SharedPtr magnet_client_;
  rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedPtr state_validity_client_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr magnet_strength_publisher_;

  rclcpp::TimerBase::SharedPtr magnet_strength_timer_;
  std::atomic<float> current_magnet_strength_{0.0F};

  std::atomic<bool> ready_{false};
  std::atomic<bool> busy_{false};
  std::atomic<bool> cancel_requested_{false};

  std::thread worker_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr tray_pose_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr storage_bin_pose_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr observe_pose_subscriber_;

  // Cached collision meshes, loaded once during MoveIt initialisation
  shape_msgs::msg::Mesh tray_mesh_;
  shape_msgs::msg::Mesh storage_bin_mesh_;

  // Latest received poses
  geometry_msgs::msg::PoseStamped tray_pose_;
  geometry_msgs::msg::PoseStamped storage_bin_pose_;
  geometry_msgs::msg::PoseStamped observe_pose_;

  // The last poses actually applied to the collision scene / planner trigger.
  // Incoming high-rate pose noise is ignored until it moves beyond the threshold.
  geometry_msgs::msg::PoseStamped last_applied_tray_pose_;
  geometry_msgs::msg::PoseStamped last_applied_storage_pose_;
  geometry_msgs::msg::PoseStamped last_planned_observe_pose_;

  bool has_tray_pose_{false};
  bool has_storage_bin_pose_{false};
  bool has_observe_pose_{false};
  bool has_applied_tray_pose_{false};
  bool has_applied_storage_pose_{false};
  bool has_planned_observe_pose_{false};
  bool collision_meshes_loaded_{false};

  std::mutex collision_scene_mutex_;

  struct StoredGlobalPath
  {
    bool valid{false};
    moveit_msgs::msg::RobotTrajectory trajectory;
    std::vector<double> start_joints;
    std::vector<double> end_joints;
    double cost{std::numeric_limits<double>::infinity()};
    std::uint64_t scene_generation{0};
  };

  struct AtomicFlagResetGuard
  {
    explicit AtomicFlagResetGuard(std::atomic<bool> & flag_ref) : flag(flag_ref) {}
    ~AtomicFlagResetGuard() {flag.store(false);}
    std::atomic<bool> & flag;
  };

  // Waypoint order: observe, tray locality, storage locality. All cached poses
  // are tool0 poses in the MoveIt planning frame.
  std::array<geometry_msgs::msg::PoseStamped, 3> global_waypoints_;
  std::array<std::vector<double>, 3> global_waypoint_joints_;
  std::array<std::array<StoredGlobalPath, 3>, 3> global_paths_;

  std::mutex move_group_mutex_;
  mutable std::mutex global_paths_mutex_;
  std::mutex replan_mutex_;
  std::condition_variable replan_cv_;
  std::thread replanning_worker_;

  std::atomic<std::uint64_t> scene_generation_{0};
  std::atomic<bool> global_paths_valid_{false};
  std::atomic<bool> replan_requested_{false};
  std::atomic<bool> shutdown_requested_{false};
  std::atomic<bool> executing_motion_{false};

  // Workspace guard (webcam 2 sees a person's arm in the ArUco marker area).
  // begin_motion_if_scene_unchanged() refuses to start any motion while
  // safety_stop_ is set; set_safety_stop() stops one already running.
  std::atomic<bool> safety_stop_{false};
  std::atomic<bool> guard_seen_{false};
  std::atomic<bool> guard_says_stop_{true};
  std::atomic<std::int64_t> guard_last_msg_ns_{0};
  bool guard_required_{false};
  double guard_timeout_s_{0.5};
  std::string safety_reason_;
  std::mutex safety_reason_mutex_;
  rclcpp::CallbackGroup::SharedPtr guard_callback_group_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr guard_subscriber_;
  rclcpp::TimerBase::SharedPtr guard_watchdog_timer_;
  std::atomic<bool> executing_global_path_{false};
  std::atomic<bool> scene_invalidated_{false};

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

    if (!std::isfinite(goal->strength_percent) || goal->strength_percent < 0.0F || goal->strength_percent > 100.0F) {
      RCLCPP_WARN(get_logger(), "Invalid strength_percent: %.2f", static_cast<double>(goal->strength_percent));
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

    // Only checked here; busy_ is set in handle_accepted. If the goal
    // response is lost (DDS: "Failed to send goal response"), rclcpp_action
    // never calls handle_accepted, and a busy_ set here would stay set and
    // reject every later goal until the node is restarted
    if (busy_.load()) {
      RCLCPP_WARN(get_logger(), "Another manipulation goal is active");
      return rclcpp_action::GoalResponse::REJECT;
    }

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
    bool expected = false;
    if (!busy_.compare_exchange_strong(expected, true)) {
      // a second goal accepted at the same moment as another one
      auto result = std::make_shared<Manipulate::Result>();
      result->success = false;
      result->message = "Another manipulation goal is active";
      goal_handle->abort(result);
      return;
    }
    cancel_requested_.store(false);
    // A newly accepted action starts against the latest scene generation.
    scene_invalidated_.store(false);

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
    struct BusyResetGuard
    {
      std::atomic<bool> & busy;
      std::condition_variable & condition;

      ~BusyResetGuard()
      {
        busy.store(false);
        condition.notify_all();
      }
    };
    BusyResetGuard busy_reset{busy_, replan_cv_};

    auto result = std::make_shared<Manipulate::Result>();
    auto feedback = std::make_shared<Manipulate::Feedback>();

    const auto goal = goal_handle->get_goal();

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
      // The task manager looks for "SAFETY STOP" to pause and retry
      // instead of failing the whole task
      if (safety_stop_.load() && message.find("SAFETY STOP") == std::string::npos) {
        result->message = safety_stop_message() + " (" + message + ")";
      }

      if (cancelled()) {
        goal_handle->canceled(result);
      } else {
        goal_handle->abort(result);
      }
    };

    try {
      if (cancelled()) {
        stop_action("Goal cancelled before execution");
        return;
      }

      if (safety_stop_.load()) {
        stop_action(safety_stop_message());
        return;
      }

      publish_stage("VALIDATING", 0.05F);

      auto target = goal->target_pose;

      // Ensures that MoveIt gets Cartesian waypoints in the base frame
      if (target.header.frame_id != "base") {
        stop_action(
          "Invalid target frame: expected 'base', received '" +
          target.header.frame_id + "'");
        return;
      }

      move_group_->setPoseReferenceFrame("base");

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

      // Converts the requested custom end-effector pose into a tool0 pose
      geometry_msgs::msg::PoseStamped target_tool0 = target;
      target_tool0.pose = calculate_tool0_pose(target.pose);

      const auto operation = goal->operation;
      const bool is_pick =
        operation == Manipulate::Goal::MOVE_PICK;
      const bool is_place =
        operation == Manipulate::Goal::MOVE_PLACE;
      const bool is_pure_move =
        operation == Manipulate::Goal::PURE_MOVE;

      std::string error;

      // PURE_MOVE: magnet remains at the requested strength throughout movement
      if (is_pure_move) {
        publish_stage("MAGNET_SET", 0.1F);

        if (!set_magnet_strength(goal->strength_percent)) {
          stop_action("Failed to confirm requested magnet strength");
          return;
        }

        if (cancelled()) {
          stop_action("Goal cancelled before pose planning");
          return;
        }

        publish_stage("PLANNING", 0.2F);

        if (!move_with_global_route(target_tool0, target_tool0, error)) {
          stop_action(error);
          return;
        }

        if (cancelled()) {
          stop_action("PURE_MOVE cancelled during motion");
          return;
        }

        result->success = true;
        result->message =
          "PURE_MOVE completed; magnet set to requested strength";

        publish_stage("COMPLETED", 1.0F);
        goal_handle->succeed(result);

        move_group_->clearPoseTargets();
        return;
      }

      // MOVE_PLACE: energises magnet before moving to the target, then performs retract cycle
      if (is_place) {
        publish_stage("MAGNET_ON", 0.1F);

        if (!set_magnet_strength(goal->strength_percent)) {
          stop_action("Failed to confirm requested magnet strength");
          return;
        }
      } else if (is_pick) {
        publish_stage("MAGNET_OFF", 0.1F);

        if (!set_magnet_strength(0.0F)) {
          stop_action("Failed to confirm magnet OFF before pickup");
          return;
        }
      }

      // Calculates the approach pose relative to the custom end-effector tip
      geometry_msgs::msg::PoseStamped approach = target;
      approach.pose = calculate_approach_pose(target.pose, static_cast<double>(goal->retract_dist));

      // Converts the approach pose into the corresponding tool0 pose
      geometry_msgs::msg::PoseStamped approach_tool0 = approach;
      approach_tool0.pose = calculate_tool0_pose(approach.pose);

      publish_stage("APPROACH_PLANNING", 0.2F);

      if (!move_with_global_route(target_tool0, approach_tool0, error)) {
        stop_action("Approach failed: " + error);
        return;
      }

      if (cancelled()) {
        stop_action("Goal cancelled at approach pose");
        return;
      }

      // Moves in a straight line from approach to target
      publish_stage("LINEAR_APPROACH", 0.4F);

      if (!move_cartesian(target_tool0.pose, error)) {
        stop_action("Linear approach failed: " + error);
        return;
      }

      if (cancelled()) {
        stop_action("Goal cancelled at target pose");
        return;
      }

      // MOVE_PICK: energises magnet after moving to the target, then performs retract cycle
      if (is_pick) {
        publish_stage("MAGNET_ON", 0.6F);

        if (!set_magnet_strength(goal->strength_percent)) {
          stop_action(
            "Reached pickup target, but failed to confirm requested magnet strength");
          return;
        }
      } else {
        publish_stage("MAGNET_OFF", 0.6F);

        if (!set_magnet_strength(0.0F)) {
          stop_action(
            "Reached placement target, but failed to confirm magnet OFF");
          return;
        }
      }

      if (cancelled()) {
        stop_action("Goal cancelled before retract");
        return;
      }

      // Retracts in a straight line back to the approach pose
      publish_stage("LINEAR_RETRACT", 0.8F);

      if (!move_cartesian(approach_tool0.pose, error)) {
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
  }

  // Constructs a box-shaped collision object using min/max coordinates
  moveit_msgs::msg::CollisionObject make_safety_box(
    const std::string & id,
    double min_x, double max_x,
    double min_y, double max_y,
    double min_z, double max_z)
  {
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = "base";
    object.id = id;

    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {
      max_x - min_x,
      max_y - min_y,
      max_z - min_z
    };

    geometry_msgs::msg::Pose pose;
    pose.position.x = (min_x + max_x) / 2.0;
    pose.position.y = (min_y + max_y) / 2.0;
    pose.position.z = (min_z + max_z) / 2.0;
    pose.orientation.w = 1.0;

    object.primitives.push_back(box);
    object.primitive_poses.push_back(pose);
    object.operation = moveit_msgs::msg::CollisionObject::ADD;
    return object;
  }

   // Loads an OBJ resource and converts its geometry into a MoveIt mesh
  shape_msgs::msg::Mesh load_collision_mesh(
    const std::string & resource,
    double scale)
  {
    std::unique_ptr<shapes::Mesh> mesh(shapes::createMeshFromResource(resource));

    if (!mesh) {
      throw std::runtime_error("Failed to load collision mesh: " + resource);
    }

    shapes::ShapeMsg shape_msg;
    shapes::constructMsgFromShape(mesh.get(), shape_msg);

    const auto * converted_mesh = boost::get<shape_msgs::msg::Mesh>(&shape_msg);

    if (!converted_mesh) {
      throw std::runtime_error("Failed to convert resource into a mesh: " + resource);
    }

    shape_msgs::msg::Mesh result = *converted_mesh;

    // Converts from mm to m
    for (auto & vertex : result.vertices) {
      vertex.x *= scale;
      vertex.y *= scale;
      vertex.z *= scale;
    }

    return result;
  }

  // Adds or updates a mesh collision object at the supplied pose
  void update_mesh_collision_object(
    const std::string & id,
    const shape_msgs::msg::Mesh & mesh,
    const geometry_msgs::msg::PoseStamped & pose)
  {
    if (pose.header.frame_id.empty()) {
      RCLCPP_WARN(
        get_logger(),
        "Cannot update collision object '%s': empty frame_id",
        id.c_str());
      return;
    }

    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = pose.header.frame_id;
    object.header.stamp = pose.header.stamp;
    object.id = id;

    object.meshes.push_back(mesh);
    object.mesh_poses.push_back(pose.pose);
    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    moveit::planning_interface::PlanningSceneInterface planning_scene;

    if (!planning_scene.applyCollisionObject(object)) {
      RCLCPP_ERROR(
        get_logger(),
        "Failed to update collision object '%s'",
        id.c_str());
      return;
    }

    RCLCPP_DEBUG(
      get_logger(),
      "Updated collision object '%s' in frame '%s'",
      id.c_str(),
      pose.header.frame_id.c_str());
  }

  // Approximates regions beyond safety planes with solid boxes
  void install_safety_collision_objects()
  {
    std::vector<moveit_msgs::msg::CollisionObject> objects;
    objects.reserve(7);

    // Defines exclusion region in x
    objects.push_back(make_safety_box(
      "safety_x_positive",
      XY_PLANE_OFFSET - PLANE_MARGIN, XY_EXTENT,
      -XY_EXTENT, XY_EXTENT,
      Z_MIN, Z_MAX));

    // Defines exclusion region in y
    objects.push_back(make_safety_box(
      "safety_y_positive",
      -XY_EXTENT, XY_EXTENT,
      XY_PLANE_OFFSET - PLANE_MARGIN, XY_EXTENT,
      Z_MIN, Z_MAX));

    // Defines exclusion region in z, with an opening for the base
    objects.push_back(make_safety_box(
      "safety_floor_north",
      -XY_EXTENT, XY_EXTENT,
      BASE_OPENING, XY_EXTENT,
      Z_MIN, SAFETY_MARGIN));

    objects.push_back(make_safety_box(
      "safety_floor_south",
      -XY_EXTENT, XY_EXTENT,
      -XY_EXTENT, -BASE_OPENING,
      Z_MIN, SAFETY_MARGIN));

    objects.push_back(make_safety_box(
      "safety_floor_west",
      -XY_EXTENT, -BASE_OPENING,
      -BASE_OPENING, BASE_OPENING,
      Z_MIN, SAFETY_MARGIN));

    objects.push_back(make_safety_box(
      "safety_floor_east",
      BASE_OPENING, XY_EXTENT,
      -BASE_OPENING, BASE_OPENING,
      Z_MIN, SAFETY_MARGIN));

    // Solid exclusion volume above z=0.90 m. Its XY footprint is deliberately
    // larger than the UR5e reach so every arm link is covered.
    objects.push_back(make_safety_box(
      "safety_z_ceiling",
      -SAFETY_CEILING_XY_EXTENT, SAFETY_CEILING_XY_EXTENT,
      -SAFETY_CEILING_XY_EXTENT, SAFETY_CEILING_XY_EXTENT,
      HARD_ARM_HEIGHT_Z, SAFETY_CEILING_TOP));

    moveit::planning_interface::PlanningSceneInterface planning_scene;
    if (!planning_scene.applyCollisionObjects(objects)) {
      throw std::runtime_error(
        "Failed to apply safety collision objects to the MoveIt planning scene");
    }

    RCLCPP_INFO(
      get_logger(),
      "Applied software safety collision objects in base frame; hard z ceiling at %.2f m",
      HARD_ARM_HEIGHT_Z);
  }

  // Determines whether a pose update is large enough to justify rebuilding
  // collision geometry and cached global trajectories. Quaternion sign is
  // ignored because q and -q represent the same rotation.
  static bool pose_changed_significantly(
    const geometry_msgs::msg::PoseStamped & a,
    const geometry_msgs::msg::PoseStamped & b)
  {
    if (a.header.frame_id != b.header.frame_id) {
      return true;
    }

    const auto & p = a.pose.position;
    const auto & q = b.pose.position;
    const double dx = p.x - q.x;
    const double dy = p.y - q.y;
    const double dz = p.z - q.z;
    if (std::sqrt(dx * dx + dy * dy + dz * dz) > POSE_REPLAN_POSITION_THRESHOLD) {
      return true;
    }

    const auto & qa = a.pose.orientation;
    const auto & qb = b.pose.orientation;
    const double na = std::sqrt(qa.x * qa.x + qa.y * qa.y + qa.z * qa.z + qa.w * qa.w);
    const double nb = std::sqrt(qb.x * qb.x + qb.y * qb.y + qb.z * qb.z + qb.w * qb.w);
    if (na < 1e-9 || nb < 1e-9) {
      return true;
    }

    const double dot = std::abs(
      (qa.x * qb.x + qa.y * qb.y + qa.z * qb.z + qa.w * qb.w) / (na * nb));
    const double angle = 2.0 * std::acos(std::clamp(dot, 0.0, 1.0));
    return angle > POSE_REPLAN_ORIENTATION_THRESHOLD;
  }

  // Checks a complete robot configuration against MoveIt's current planning scene.
  // Candidate states are checked once during IK generation; OMPL/Pilz then
  // independently collision-check the generated motion.
  bool is_robot_state_valid(
    const moveit::core::RobotState & state,
    std::string & reason)
  {
    if (!state_validity_client_) {
      reason = "State validity client is not initialised";
      return false;
    }

    if (!state_validity_client_->service_is_ready() &&
        !state_validity_client_->wait_for_service(std::chrono::seconds(2)))
    {
      reason = "/check_state_validity service unavailable";
      return false;
    }

    auto request = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
    moveit::core::robotStateToRobotStateMsg(state, request->robot_state);
    request->group_name = move_group_->getName();

    auto future = state_validity_client_->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
      reason = "Timed out waiting for MoveIt state validity response";
      return false;
    }

    const auto response = future.get();
    if (!response->valid) {
      reason = "MoveIt reports that the robot configuration is invalid";
      if (!response->contacts.empty()) {
        const auto & contact = response->contacts.front();
        reason += ": " + contact.contact_body_1 + " collides with " +
          contact.contact_body_2;
      }
      return false;
    }

    reason.clear();
    return true;
  }

  // ------------------------------------------------------------------
  // Workspace guard
  // ------------------------------------------------------------------
  template<typename T>
  T param_or_declare(const std::string & name, const T & fallback)
  {
    // automatically_declare_parameters_from_overrides may already have
    // declared it (when set from a launch file / YAML)
    if (!has_parameter(name)) {
      declare_parameter<T>(name, fallback);
    }
    return get_parameter(name).get_value<T>();
  }

  static std::int64_t steady_now_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void setup_workspace_guard()
  {
    const bool enabled = param_or_declare<bool>("workspace_guard_enabled", true);
    const auto topic = param_or_declare<std::string>(
      "workspace_guard_topic", "/workspace_guard/stop");
    // true: the arm will not move until the guard has been heard from.
    // false: the guard is optional, but once heard from, losing its
    // heartbeat stops the arm.
    guard_required_ = param_or_declare<bool>("workspace_guard_required", false);
    guard_timeout_s_ = param_or_declare<double>("workspace_guard_timeout", 0.5);

    if (!enabled) {
      RCLCPP_WARN(get_logger(), "Workspace guard DISABLED (workspace_guard_enabled:=false)");
      return;
    }

    // Own callback group so a stop is never queued behind other callbacks
    guard_callback_group_ = create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = guard_callback_group_;

    guard_subscriber_ = create_subscription<std_msgs::msg::Bool>(
      topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr message) {
        guard_says_stop_.store(message->data);
        guard_last_msg_ns_.store(steady_now_ns());
        guard_seen_.store(true);
        evaluate_workspace_guard();
      },
      options);

    guard_watchdog_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      [this]() {evaluate_workspace_guard();},
      guard_callback_group_);

    if (guard_required_) {
      set_safety_stop(true, "waiting for the workspace guard on " + topic);
    }
    RCLCPP_INFO(
      get_logger(), "Workspace guard listening on %s (required: %s, timeout %.2f s)",
      topic.c_str(), guard_required_ ? "yes" : "no", guard_timeout_s_);
  }

  void evaluate_workspace_guard()
  {
    if (!guard_seen_.load()) {
      if (guard_required_) {
        set_safety_stop(true, "no message from the workspace guard yet");
      }
      return;
    }
    const double age =
      static_cast<double>(steady_now_ns() - guard_last_msg_ns_.load()) * 1e-9;
    if (guard_timeout_s_ > 0.0 && age > guard_timeout_s_) {
      set_safety_stop(true, "workspace guard heartbeat lost");
    } else if (guard_says_stop_.load()) {
      set_safety_stop(true, "human arm in the workspace (or guard not ready)");
    } else {
      set_safety_stop(false, "workspace clear");
    }

    // A stop that lands between begin_motion_if_scene_unchanged() and the
    // trajectory actually starting would be missed by a single stop(), so
    // keep stopping while a motion is still marked as executing
    if (safety_stop_.load() && executing_motion_.load() && move_group_) {
      move_group_->stop();
    }
  }

  void set_safety_stop(bool stop, const std::string & reason)
  {
    // Set without waiting for any lock, so a stop takes effect at once
    const bool previous = safety_stop_.exchange(stop);
    if (previous == stop) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(safety_reason_mutex_);
      safety_reason_ = reason;
    }
    if (stop) {
      if (executing_motion_.load() && move_group_) {
        move_group_->stop();
      }
      RCLCPP_ERROR(get_logger(), "SAFETY STOP: %s - halting the arm", reason.c_str());
      // Barrier: a motion that passed the check in
      // begin_motion_if_scene_unchanged() just before the flag was set has
      // marked itself executing by the time this lock is free - stop it too
      {
        std::lock_guard<std::mutex> lock(collision_scene_mutex_);
      }
      if (executing_motion_.load() && move_group_) {
        move_group_->stop();
      }
    } else {
      RCLCPP_WARN(get_logger(), "Safety stop cleared: %s - motion allowed again", reason.c_str());
    }
  }

  std::string safety_stop_message()
  {
    std::lock_guard<std::mutex> lock(safety_reason_mutex_);
    return "SAFETY STOP (workspace guard): " + safety_reason_;
  }

  void request_replanning()
  {
    replan_requested_.store(true);
    replan_cv_.notify_one();
  }

  void invalidate_global_paths(const char * source)
  {
    scene_generation_.fetch_add(1);
    global_paths_valid_.store(false);
    scene_invalidated_.store(true);

    RCLCPP_INFO(
      get_logger(),
      "Received a significant %s pose update; cached global paths invalidated",
      source);

    // Stop an in-flight trajectory when its collision scene has just changed.
    // MoveGroupInterface::stop() is specifically intended to stop active motion.
    if (executing_motion_.load() && move_group_) {
      move_group_->stop();
    }

    request_replanning();
  }

  bool begin_motion_if_scene_unchanged(
    std::uint64_t expected_generation,
    std::string & error)
  {
    // Pose callbacks take the same mutex while changing collision geometry and
    // incrementing scene_generation_. Setting executing_motion_ under this lock
    // closes the check-to-execute race: a later update will stop the motion.
    std::lock_guard<std::mutex> lock(collision_scene_mutex_);
    if (safety_stop_.load()) {
      error = "SAFETY STOP (workspace guard): refusing to start a motion";
      return false;
    }
    if (scene_generation_.load() != expected_generation) {
      error = "Collision scene changed after planning; refusing to execute the stale trajectory";
      return false;
    }
    executing_motion_.store(true);
    return true;
  }

  void tray_pose_callback(
    const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    bool changed = false;
    {
      std::lock_guard<std::mutex> lock(collision_scene_mutex_);
      tray_pose_ = *message;
      if (!has_applied_tray_pose_ ||
          pose_changed_significantly(last_applied_tray_pose_, *message))
      {
        changed = true;
        last_applied_tray_pose_ = *message;
        has_applied_tray_pose_ = true;

        if (collision_meshes_loaded_) {
          update_mesh_collision_object("unsorted_tray", tray_mesh_, tray_pose_);
        }
      }
      has_tray_pose_ = true;
      if (changed) {
        invalidate_global_paths("tray");
      }
    }
  }

  void storage_bin_pose_callback(
    const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    bool changed = false;
    {
      std::lock_guard<std::mutex> lock(collision_scene_mutex_);
      storage_bin_pose_ = *message;
      if (!has_applied_storage_pose_ ||
          pose_changed_significantly(last_applied_storage_pose_, *message))
      {
        changed = true;
        last_applied_storage_pose_ = *message;
        has_applied_storage_pose_ = true;

        if (collision_meshes_loaded_) {
          update_mesh_collision_object("storage_bin_rack", storage_bin_mesh_, storage_bin_pose_);
        }
      }
      has_storage_bin_pose_ = true;
      if (changed) {
        invalidate_global_paths("storage-bin-rack");
      }
    }
  }

  void observe_pose_callback(
    const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    bool changed = false;
    {
      std::lock_guard<std::mutex> lock(collision_scene_mutex_);
      observe_pose_ = *message;
      if (!has_planned_observe_pose_ ||
          pose_changed_significantly(last_planned_observe_pose_, *message))
      {
        changed = true;
        last_planned_observe_pose_ = *message;
        has_planned_observe_pose_ = true;
      }
      has_observe_pose_ = true;
      if (changed) {
        invalidate_global_paths("observe");
      }
    }
  }

  void start_replanning_worker()
  {
    if (replanning_worker_.joinable()) {
      return;
    }

    replanning_worker_ = std::thread([this]() {
      while (rclcpp::ok() && !shutdown_requested_.load()) {
        {
          std::unique_lock<std::mutex> lock(replan_mutex_);
          replan_cv_.wait(lock, [this]() {
            return shutdown_requested_.load() || replan_requested_.load();
          });
          if (shutdown_requested_.load()) {
            break;
          }
          replan_requested_.store(false);
        }

        // Coalesce a short burst of pose messages into one expensive planning pass.
        std::this_thread::sleep_for(
          std::chrono::duration<double>(REPLAN_DEBOUNCE_SECONDS));

        while (busy_.load() && !shutdown_requested_.load()) {
          std::unique_lock<std::mutex> lock(replan_mutex_);
          replan_cv_.wait_for(
            lock, std::chrono::duration<double>(PREPLAN_WAIT_WHEN_BUSY_SECONDS));
        }
        if (shutdown_requested_.load()) {
          break;
        }

        try {
          std::string error;
          if (!generate_preplanned_paths(error)) {
            if (!error.empty()) {
              RCLCPP_WARN(get_logger(), "Global path pre-planning not ready: %s", error.c_str());
            }
          }
        } catch (const std::exception & e) {
          global_paths_valid_.store(false);
          {
            std::lock_guard<std::mutex> motion_lock(move_group_mutex_);
            move_group_->setStartStateToCurrentState();
            move_group_->setPlanningPipelineId("move_group");
            move_group_->setPlannerId("RRTConnectkConfigDefault");
            move_group_->setPlanningTime(MAX_PLAN_TIME);
            move_group_->setNumPlanningAttempts(MAX_PLAN_ATTEMPT);
            move_group_->setGoalJointTolerance(JOINT_TOL);
          }
          RCLCPP_ERROR(get_logger(), "Global path pre-planning exception: %s", e.what());
        }
      }
    });
  }

  bool build_global_waypoints(
    std::array<geometry_msgs::msg::PoseStamped, 3> & waypoints,
    std::string & error)
  {
    geometry_msgs::msg::PoseStamped observe;
    geometry_msgs::msg::PoseStamped rack;
    {
      std::lock_guard<std::mutex> lock(collision_scene_mutex_);
      if (!has_observe_pose_ || !has_storage_bin_pose_ || !has_tray_pose_) {
        error = "Waiting for /observe_pose, /tray_pose and /storage_bin_rack_pose";
        return false;
      }
      observe = observe_pose_;
      rack = storage_bin_pose_;
    }

    if (observe.header.frame_id != "base" || rack.header.frame_id != "base") {
      error = "/observe_pose and /storage_bin_rack_pose must use frame_id 'base'";
      return false;
    }

    const auto valid_quaternion = [](const geometry_msgs::msg::Quaternion & q) {
      const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
      return std::isfinite(n) && n > 1e-9;
    };
    if (!valid_quaternion(observe.pose.orientation) ||
        !valid_quaternion(rack.pose.orientation))
    {
      error = "A waypoint source pose has an invalid quaternion";
      return false;
    }

    Eigen::Quaterniond q_observe(
      observe.pose.orientation.w,
      observe.pose.orientation.x,
      observe.pose.orientation.y,
      observe.pose.orientation.z);
    q_observe.normalize();
    observe.pose.orientation.x = q_observe.x();
    observe.pose.orientation.y = q_observe.y();
    observe.pose.orientation.z = q_observe.z();
    observe.pose.orientation.w = q_observe.w();

    // Waypoint 0: /observe_pose.
    waypoints[0] = observe;

    // Waypoint 1: same pose, but with its base-frame z coordinate divided by 3.
    waypoints[1] = observe;
    waypoints[1].pose.position.z /= 3.0;

    // Waypoint 2: rack_T_local * local pose. The supplied translation is
    // expressed in metres and the supplied quaternion in XYZW order.
    Eigen::Quaterniond q_base_rack(
      rack.pose.orientation.w,
      rack.pose.orientation.x,
      rack.pose.orientation.y,
      rack.pose.orientation.z);
    q_base_rack.normalize();

    Eigen::Quaterniond q_rack_local(0.0, 0.0, 1.0, 1.0);
    q_rack_local.normalize();

    const Eigen::Vector3d p_rack_local(-0.170, -0.280, 0.280);
    const Eigen::Vector3d p_base_rack(
      rack.pose.position.x, rack.pose.position.y, rack.pose.position.z);
    const Eigen::Vector3d p_base_local = p_base_rack + q_base_rack * p_rack_local;
    const Eigen::Quaterniond q_base_local = q_base_rack * q_rack_local;

    waypoints[2].header = rack.header;
    waypoints[2].header.frame_id = "base";
    waypoints[2].pose.position.x = p_base_local.x();
    waypoints[2].pose.position.y = p_base_local.y();
    waypoints[2].pose.position.z = p_base_local.z();
    waypoints[2].pose.orientation.x = q_base_local.x();
    waypoints[2].pose.orientation.y = q_base_local.y();
    waypoints[2].pose.orientation.z = q_base_local.z();
    waypoints[2].pose.orientation.w = q_base_local.w();

    // The task/action interface specifies the custom magnet-tip pose. MoveIt
    // plans for tool0, so all three cached waypoints receive the same offset.
    for (auto & waypoint : waypoints) {
      waypoint.pose = calculate_tool0_pose(waypoint.pose);
    }
    return true;
  }

  // Returns the highest origin height among the main manipulator links,
  // measured in the robot base frame rather than the model root/world frame.
  double maximum_arm_link_height_in_base(
    const moveit::core::RobotState & state) const
  {
    const auto model = state.getRobotModel();
    const Eigen::Isometry3d model_to_base = state.getFrameTransform("base").inverse();
    const std::array<const char *, 7> arm_links = {
      "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link",
      "wrist_2_link", "wrist_3_link", "tool0"};

    double maximum_z = -std::numeric_limits<double>::infinity();
    for (const char * link : arm_links) {
      if (model->getLinkModel(link)) {
        const Eigen::Isometry3d link_in_base =
          model_to_base * state.getGlobalLinkTransform(link);
        maximum_z = std::max(maximum_z, link_in_base.translation().z());
      }
    }
    return maximum_z;
  }

  double posture_penalty(const moveit::core::RobotState & state) const
  {
    double penalty = 0.0;
    const auto model = state.getRobotModel();
    const Eigen::Isometry3d model_to_base = state.getFrameTransform("base").inverse();

    // A redundant link-origin guard complements the full collision geometry
    // ceiling installed in the planning scene.
    const double maximum_arm_z = maximum_arm_link_height_in_base(state);
    if (maximum_arm_z >= HARD_ARM_HEIGHT_Z) {
      return std::numeric_limits<double>::infinity();
    }

    if (model->getLinkModel("forearm_link")) {
      const Eigen::Isometry3d elbow_in_base =
        model_to_base * state.getGlobalLinkTransform("forearm_link");
      const double elbow_z = elbow_in_base.translation().z();
      if (elbow_z < ELBOW_HARD_MIN_Z) {
        return std::numeric_limits<double>::infinity();
      }
      if (elbow_z < ELBOW_SOFT_MIN_Z) {
        const double d = ELBOW_SOFT_MIN_Z - elbow_z;
        penalty += ELBOW_PENALTY_WEIGHT * d * d;
      }
    }

    if (maximum_arm_z > SOFT_ARM_HEIGHT_Z) {
      const double d = maximum_arm_z - SOFT_ARM_HEIGHT_Z;
      penalty += ARM_HEIGHT_PENALTY_WEIGHT * d * d;
    }
    return penalty;
  }

  double trajectory_cost(
    const moveit_msgs::msg::RobotTrajectory & trajectory,
    const moveit::core::RobotModelConstPtr & model) const
  {
    const auto & joint_trajectory = trajectory.joint_trajectory;
    if (joint_trajectory.points.size() < 2 || joint_trajectory.joint_names.empty()) {
      return std::numeric_limits<double>::infinity();
    }

    moveit::core::RobotState state(model);
    state.setToDefaultValues();
    std::vector<double> previous = joint_trajectory.points.front().positions;
    double cost = 0.0;

    for (std::size_t point_index = 0;
         point_index < joint_trajectory.points.size(); ++point_index)
    {
      const auto & point = joint_trajectory.points[point_index];
      if (point.positions.size() != joint_trajectory.joint_names.size()) {
        return std::numeric_limits<double>::infinity();
      }

      if (point_index > 0) {
        for (std::size_t j = 0; j < point.positions.size(); ++j) {
          const double delta = std::abs(point.positions[j] - previous[j]);
          const bool wrist =
            joint_trajectory.joint_names[j].find("wrist_") != std::string::npos;
          const double weight = wrist ? WRIST_JOINT_WEIGHT : 1.0;
          cost += weight * delta;
          if (wrist) {
            cost += WRIST_DELTA_SQUARED_WEIGHT * delta * delta;
          }
        }
      }
      previous = point.positions;

      for (std::size_t j = 0; j < point.positions.size(); ++j) {
        state.setVariablePosition(joint_trajectory.joint_names[j], point.positions[j]);
      }
      state.update();
      if (maximum_arm_link_height_in_base(state) >= HARD_ARM_HEIGHT_Z) {
        return std::numeric_limits<double>::infinity();
      }
      const double posture = posture_penalty(state);
      if (!std::isfinite(posture)) {
        // A path passing through an elbow-near-floor configuration is strongly
        // disfavoured; the waypoint endpoints themselves are hard-filtered.
        cost += 10000.0;
      } else {
        cost += posture;
      }
    }
    return cost;
  }

  bool generate_preplanned_paths(std::string & error)
  {
    const auto planning_started = std::chrono::steady_clock::now();
    const std::uint64_t generation = scene_generation_.load();
    std::array<geometry_msgs::msg::PoseStamped, 3> waypoints;
    if (!build_global_waypoints(waypoints, error)) {
      return false;
    }
    if (scene_generation_.load() != generation) {
      error = "Pose/collision scene changed while waypoint poses were being captured";
      request_replanning();
      return false;
    }

    std::lock_guard<std::mutex> motion_lock(move_group_mutex_);
    const auto current_state = move_group_->getCurrentState(WAIT_TIME);
    if (!current_state) {
      error = "Robot state unavailable during global pre-planning";
      return false;
    }

    const auto * group = current_state->getJointModelGroup(move_group_->getName());
    if (!group) {
      error = "MoveIt planning group was not found in the robot model";
      return false;
    }

    // IK candidates are collision-checked once here, then reused for every edge.
    std::array<std::vector<std::vector<double>>, 3> waypoint_candidates;
    std::array<std::vector<double>, 3> waypoint_joints;

    for (std::size_t i = 0; i < waypoints.size(); ++i) {
      auto solutions = ik_solutions_nearest_first(waypoints[i].pose, *current_state);
      if (solutions.empty()) {
        error = "No collision-free IK solution for global waypoint " + std::to_string(i);
        return false;
      }

      if (solutions.size() > MAX_SAFE_IK_CANDIDATES) {
        solutions.resize(MAX_SAFE_IK_CANDIDATES);
      }
      waypoint_candidates[i] = std::move(solutions);
      waypoint_joints[i] = waypoint_candidates[i].front();

      RCLCPP_INFO(
        get_logger(),
        "Global waypoint %zu has %zu safe IK configurations",
        i, waypoint_candidates[i].size());
    }

    std::array<std::array<StoredGlobalPath, 3>, 3> new_paths;
    move_group_->setPoseReferenceFrame("base");
    move_group_->setPlanningPipelineId("move_group");
    move_group_->setPlannerId("RRTstarkConfigDefault");
    move_group_->setPlanningTime(GLOBAL_PLAN_TIME);
    move_group_->setNumPlanningAttempts(1);
    move_group_->setGoalJointTolerance(JOINT_TOL);

    for (std::size_t from = 0; from < waypoints.size(); ++from) {
      for (std::size_t to = 0; to < waypoints.size(); ++to) {
        if (from == to) {
          continue;
        }

        StoredGlobalPath best;
        std::size_t selected_from = 0;
        std::size_t selected_to = 0;
        std::size_t pair_attempts = 0;
        const auto & start_candidates = waypoint_candidates[from];
        const auto & goal_candidates = waypoint_candidates[to];
        const std::size_t maximum_rank =
          start_candidates.size() + goal_candidates.size() - 2;

        // Try the lowest combined-rank IK pairs first. Limiting this to three
        // pairs retains the best-ranked alternatives without an exhaustive
        // Cartesian product of all IK branches.
        for (std::size_t rank = 0;
             rank <= maximum_rank && !best.valid; ++rank)
        {
          for (std::size_t start_index = 0;
               start_index < start_candidates.size() && !best.valid; ++start_index)
          {
            if (rank < start_index) {
              continue;
            }
            const std::size_t goal_index = rank - start_index;
            if (goal_index >= goal_candidates.size()) {
              continue;
            }
            if (pair_attempts >= MAX_GLOBAL_IK_PAIRS_PER_EDGE) {
              break;
            }
            ++pair_attempts;

            const auto & start_joints = start_candidates[start_index];
            const auto & goal_joints = goal_candidates[goal_index];

            RCLCPP_INFO(
              get_logger(),
              "Trying transfer %zu -> %zu using IK candidates %zu -> %zu",
              from, to, start_index, goal_index);

            auto start_state = std::make_shared<moveit::core::RobotState>(*current_state);
            start_state->setJointGroupPositions(group, start_joints);
            start_state->update();

            // Candidate states were checked against the live MoveIt scene during
            // IK generation. The actual planning request collision-checks both
            // endpoints and every state along the generated trajectory.
            move_group_->setStartState(*start_state);
            if (!move_group_->setJointValueTarget(goal_joints)) {
              RCLCPP_WARN(
                get_logger(),
                "MoveIt rejected goal candidate %zu for waypoint %zu",
                goal_index, to);
              continue;
            }

            move_group_->setPlanningPipelineId("move_group");
            move_group_->setPlannerId("RRTstarkConfigDefault");
            move_group_->setPlanningTime(GLOBAL_PLAN_TIME);
            move_group_->setNumPlanningAttempts(1);

            StoredGlobalPath pair_best;
            for (int attempt = 0; attempt < GLOBAL_PLAN_CANDIDATES; ++attempt) {
              if (scene_generation_.load() != generation || shutdown_requested_.load()) {
                error = "Pose/collision scene changed during pre-planning; discarding candidates";
                global_paths_valid_.store(false);
                move_group_->setStartStateToCurrentState();
                move_group_->setPlanningPipelineId("move_group");
                move_group_->setPlannerId("RRTConnectkConfigDefault");
                move_group_->setPlanningTime(MAX_PLAN_TIME);
                move_group_->setNumPlanningAttempts(MAX_PLAN_ATTEMPT);
                return false;
              }

              MoveGroup::Plan candidate;
              if (!move_group_->plan(candidate)) {
                continue;
              }

              const double cost = trajectory_cost(
                candidate.trajectory_, current_state->getRobotModel());
              if (std::isfinite(cost) && cost < pair_best.cost) {
                pair_best.valid = true;
                pair_best.trajectory = candidate.trajectory_;
                pair_best.start_joints = start_joints;
                pair_best.end_joints = goal_joints;
                pair_best.cost = cost;
                pair_best.scene_generation = generation;
              }
            }

            // One short RRTConnect fallback protects against RRTstar setup or
            // convergence failures without multiplying fallback cost by three.
            if (!pair_best.valid) {
              RCLCPP_WARN(
                get_logger(),
                "RRTstar failed for %zu -> %zu using candidates %zu -> %zu; trying RRTConnect",
                from, to, start_index, goal_index);

              move_group_->setPlannerId("RRTConnectkConfigDefault");
              move_group_->setPlanningTime(MAX_PLAN_TIME);
              move_group_->setNumPlanningAttempts(1);

              for (int attempt = 0;
                   attempt < GLOBAL_CONNECT_FALLBACK_ATTEMPTS && !pair_best.valid;
                   ++attempt)
              {
                if (scene_generation_.load() != generation || shutdown_requested_.load()) {
                  error = "Pose/collision scene changed during RRTConnect fallback";
                  global_paths_valid_.store(false);
                  move_group_->setStartStateToCurrentState();
                  move_group_->setPlanningPipelineId("move_group");
                  move_group_->setPlannerId("RRTConnectkConfigDefault");
                  move_group_->setPlanningTime(MAX_PLAN_TIME);
                  move_group_->setNumPlanningAttempts(MAX_PLAN_ATTEMPT);
                  return false;
                }

                MoveGroup::Plan candidate;
                if (!move_group_->plan(candidate)) {
                  continue;
                }

                const double cost = trajectory_cost(
                  candidate.trajectory_, current_state->getRobotModel());
                if (std::isfinite(cost)) {
                  pair_best.valid = true;
                  pair_best.trajectory = candidate.trajectory_;
                  pair_best.start_joints = start_joints;
                  pair_best.end_joints = goal_joints;
                  pair_best.cost = cost;
                  pair_best.scene_generation = generation;
                }
              }
            }

            // Restore the RRTstar settings for the next candidate pair.
            move_group_->setPlannerId("RRTstarkConfigDefault");
            move_group_->setPlanningTime(GLOBAL_PLAN_TIME);
            move_group_->setNumPlanningAttempts(1);

            if (pair_best.valid) {
              best = std::move(pair_best);
              selected_from = start_index;
              selected_to = goal_index;
            }
          }
        }

        if (!best.valid) {
          RCLCPP_ERROR(
            get_logger(),
            "Could not pre-plan global transfer %zu -> %zu after %zu IK pair attempts",
            from, to, pair_attempts);
        } else {
          RCLCPP_INFO(
            get_logger(),
            "Cached global transfer %zu -> %zu using IK candidates %zu -> %zu (cost %.3f)",
            from, to, selected_from, selected_to, best.cost);
        }
        new_paths[from][to] = std::move(best);
      }
    }

    move_group_->setStartStateToCurrentState();
    move_group_->setPlanningPipelineId("move_group");
    move_group_->setPlannerId("RRTConnectkConfigDefault");
    move_group_->setPlanningTime(MAX_PLAN_TIME);
    move_group_->setNumPlanningAttempts(MAX_PLAN_ATTEMPT);
    move_group_->setGoalJointTolerance(JOINT_TOL);

    bool all_paths_valid = true;
    for (std::size_t i = 0; i < waypoints.size(); ++i) {
      for (std::size_t j = 0; j < waypoints.size(); ++j) {
        if (i != j && !new_paths[i][j].valid) {
          all_paths_valid = false;
        }
      }
    }

    {
      std::lock_guard<std::mutex> scene_lock(collision_scene_mutex_);
      if (scene_generation_.load() != generation) {
        error = "Pose/collision scene changed before cached paths could be installed";
        global_paths_valid_.store(false);
        request_replanning();
        return false;
      }

      std::lock_guard<std::mutex> paths_lock(global_paths_mutex_);
      global_waypoints_ = waypoints;
      global_waypoint_joints_ = waypoint_joints;
      global_paths_ = std::move(new_paths);
      global_paths_valid_.store(all_paths_valid);
      if (all_paths_valid) {
        scene_invalidated_.store(false);
      }
    }

    const double elapsed_seconds = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - planning_started).count();
    RCLCPP_INFO(
      get_logger(),
      "Global pre-planning completed in %.2f s (budget: %zu IK pairs/edge, "
      "%d RRTstar plans/pair at %.1f s each)",
      elapsed_seconds, MAX_GLOBAL_IK_PAIRS_PER_EDGE,
      GLOBAL_PLAN_CANDIDATES, GLOBAL_PLAN_TIME);

    if (all_paths_valid) {
      RCLCPP_INFO(get_logger(), "All six directed global transfer paths are ready");
      error.clear();
      return true;
    }

    error = "One or more waypoint-to-waypoint paths could not be generated; online planning remains available";
    return false;
  }

  int nearest_global_waypoint(
    const geometry_msgs::msg::PoseStamped & pose,
    double & distance) const
  {
    int best_index = -1;
    distance = std::numeric_limits<double>::infinity();
    std::lock_guard<std::mutex> lock(global_paths_mutex_);
    for (std::size_t i = 0; i < global_waypoints_.size(); ++i) {
      const auto & waypoint = global_waypoints_[i].pose.position;
      const auto & p = pose.pose.position;
      const double dx = p.x - waypoint.x;
      const double dy = p.y - waypoint.y;
      const double dz = p.z - waypoint.z;
      const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (d < distance) {
        distance = d;
        best_index = static_cast<int>(i);
      }
    }
    return best_index;
  }

  bool move_to_joint_waypoint(
    const std::vector<double> & target_joints,
    std::string & error)
  {
    std::lock_guard<std::mutex> motion_lock(move_group_mutex_);
    const std::uint64_t planning_generation = scene_generation_.load();
    move_group_->setStartStateToCurrentState();
    move_group_->setGoalJointTolerance(JOINT_TOL);
    if (!move_group_->setJointValueTarget(target_joints)) {
      error = "MoveIt rejected the joint target for the selected global waypoint";
      return false;
    }

    MoveGroup::Plan plan;
    bool planned = false;

    // First try a Pilz PTP (joint-space point-to-point / MoveJ-like) move. If
    // the Pilz pipeline is unavailable or reports a collision, fall back to
    // OMPL, which can find a detour around the collision objects.
    move_group_->setPlanningPipelineId("pilz_industrial_motion_planner");
    move_group_->setPlannerId("PTP");
    move_group_->setPlanningTime(MAX_PLAN_TIME);
    planned = static_cast<bool>(move_group_->plan(plan));

    if (!planned) {
      RCLCPP_WARN(get_logger(), "PTP to global waypoint failed; trying OMPL");
      move_group_->setPlanningPipelineId("move_group");
      move_group_->setPlannerId("RRTConnectkConfigDefault");
      move_group_->setStartStateToCurrentState();
      move_group_->setJointValueTarget(target_joints);
      for (int attempt = 0; attempt < MAX_PLAN_RETRIES && !planned; ++attempt) {
        planned = static_cast<bool>(move_group_->plan(plan));
      }
    }

    move_group_->setPlanningPipelineId("move_group");
    move_group_->setPlannerId("RRTConnectkConfigDefault");
    move_group_->setPlanningTime(MAX_PLAN_TIME);
    move_group_->setNumPlanningAttempts(MAX_PLAN_ATTEMPT);

    if (!planned) {
      error = "Neither Pilz PTP nor OMPL could reach the selected waypoint joint configuration";
      return false;
    }
    if (cancel_requested_.load()) {
      error = "Waypoint movement cancelled before execution";
      return false;
    }
    if (!begin_motion_if_scene_unchanged(planning_generation, error)) {
      return false;
    }
    AtomicFlagResetGuard motion_guard(executing_motion_);
    const bool executed = static_cast<bool>(move_group_->execute(plan));
    if (!executed) {
      error = "Failed to execute the joint-space move to a global waypoint";
      return false;
    }
    return true;
  }

  bool move_to_local_pose_ptp(
    const geometry_msgs::msg::PoseStamped & target,
    std::string & error)
  {
    std::lock_guard<std::mutex> motion_lock(move_group_mutex_);
    const std::uint64_t planning_generation = scene_generation_.load();
    move_group_->setPoseReferenceFrame("base");
    move_group_->setStartStateToCurrentState();

    const auto current_state = move_group_->getCurrentState(WAIT_TIME);
    if (!current_state) {
      error = "Current robot state unavailable for local PTP movement";
      return false;
    }

    const auto solutions = ik_solutions_nearest_first(target.pose, *current_state);
    if (solutions.empty()) {
      error = "No safe IK solution for the local PTP target";
      return false;
    }

    move_group_->setPlanningPipelineId("pilz_industrial_motion_planner");
    move_group_->setPlannerId("PTP");
    move_group_->setPlanningTime(MAX_PLAN_TIME);
    move_group_->setGoalJointTolerance(JOINT_TOL);
    move_group_->setStartStateToCurrentState();
    if (!move_group_->setJointValueTarget(solutions.front())) {
      move_group_->setPlanningPipelineId("move_group");
      move_group_->setPlannerId("RRTConnectkConfigDefault");
      error = "MoveIt rejected the IK joint target for local PTP movement";
      return false;
    }

    MoveGroup::Plan plan;
    const bool planned = static_cast<bool>(move_group_->plan(plan));

    move_group_->setPlanningPipelineId("move_group");
    move_group_->setPlannerId("RRTConnectkConfigDefault");
    move_group_->setPlanningTime(MAX_PLAN_TIME);
    move_group_->setNumPlanningAttempts(MAX_PLAN_ATTEMPT);

    if (!planned) {
      error =
        "Local Pilz PTP movement was rejected (possible collision or Pilz pipeline unavailable); "
        "no obstacle-avoiding detour was attempted for this local segment";
      return false;
    }
    if (cancel_requested_.load()) {
      error = "Local PTP movement cancelled before execution";
      return false;
    }
    if (!begin_motion_if_scene_unchanged(planning_generation, error)) {
      return false;
    }
    AtomicFlagResetGuard motion_guard(executing_motion_);
    const bool executed = static_cast<bool>(move_group_->execute(plan));
    if (!executed) {
      error = "Local Pilz PTP trajectory execution failed";
      return false;
    }
    return true;
  }

  bool execute_cached_global_path(
    std::size_t from,
    std::size_t to,
    std::string & error)
  {
    StoredGlobalPath path;
    {
      std::lock_guard<std::mutex> paths_lock(global_paths_mutex_);
      path = global_paths_[from][to];
    }
    if (!path.valid || path.scene_generation != scene_generation_.load()) {
      error = "Cached global trajectory is stale or unavailable";
      return false;
    }

    std::lock_guard<std::mutex> motion_lock(move_group_mutex_);
    const auto current_state = move_group_->getCurrentState(WAIT_TIME);
    if (!current_state) {
      error = "Current robot state unavailable before cached trajectory execution";
      return false;
    }

    const auto * group = current_state->getJointModelGroup(move_group_->getName());
    if (!group) {
      error = "MoveIt planning group unavailable during cached-path validation";
      return false;
    }
    std::vector<double> actual_joints;
    current_state->copyJointGroupPositions(group, actual_joints);
    if (actual_joints.size() != path.start_joints.size()) {
      error = "Cached trajectory joint layout no longer matches the robot model";
      return false;
    }

    double maximum_start_error = 0.0;
    for (std::size_t i = 0; i < actual_joints.size(); ++i) {
      maximum_start_error = std::max(
        maximum_start_error, std::abs(actual_joints[i] - path.start_joints[i]));
    }
    if (maximum_start_error > PREPLANNED_START_TOLERANCE) {
      error = "Robot is not sufficiently close to the cached trajectory start configuration";
      return false;
    }

    if (path.scene_generation != scene_generation_.load()) {
      error = "Collision scene changed immediately before cached trajectory execution";
      return false;
    }
    if (cancel_requested_.load()) {
      error = "Cached global trajectory cancelled before execution";
      return false;
    }

    if (!begin_motion_if_scene_unchanged(path.scene_generation, error)) {
      return false;
    }
    AtomicFlagResetGuard motion_guard(executing_motion_);
    executing_global_path_.store(true);
    AtomicFlagResetGuard global_path_guard(executing_global_path_);
    const bool executed = static_cast<bool>(move_group_->execute(path.trajectory));
    if (!executed) {
      error = "Execution of the cached global trajectory failed";
      return false;
    }
    if (path.scene_generation != scene_generation_.load()) {
      error = "Collision scene changed during cached trajectory execution";
      return false;
    }

    const auto final_state = move_group_->getCurrentState(WAIT_TIME);
    if (!final_state) {
      error = "Could not verify the final state after cached trajectory execution";
      return false;
    }
    std::vector<double> final_joints;
    final_state->copyJointGroupPositions(group, final_joints);
    if (final_joints.size() != path.end_joints.size()) {
      error = "Cached trajectory end-state joint layout does not match the robot model";
      return false;
    }
    double maximum_end_error = 0.0;
    for (std::size_t i = 0; i < final_joints.size(); ++i) {
      maximum_end_error = std::max(
        maximum_end_error, std::abs(final_joints[i] - path.end_joints[i]));
    }
    if (maximum_end_error > PREPLANNED_START_TOLERANCE) {
      error = "Robot did not finish sufficiently close to the cached waypoint configuration";
      return false;
    }
    return true;
  }

  bool move_with_global_route(
    const geometry_msgs::msg::PoseStamped & requested_target,
    const geometry_msgs::msg::PoseStamped & final_local_pose,
    std::string & error)
  {
    // No cached route is used until every directed edge has been generated
    // against the current collision-scene generation.
    if (!global_paths_valid_.load() || scene_invalidated_.load()) {
      return move_to_pose(final_local_pose, error);
    }

    geometry_msgs::msg::PoseStamped current_pose;
    {
      std::lock_guard<std::mutex> motion_lock(move_group_mutex_);
      current_pose = move_group_->getCurrentPose();
    }

    double current_distance = 0.0;
    double target_distance = 0.0;
    const int from = nearest_global_waypoint(current_pose, current_distance);
    const int to = nearest_global_waypoint(requested_target, target_distance);

    // Use the cached global graph only when both endpoints are within 20 cm of
    // one of the named transfer waypoints. Otherwise preserve the prior online
    // MoveIt pose-planning behaviour.
    if (from < 0 || to < 0 ||
        current_distance > GLOBAL_WAYPOINT_RADIUS ||
        target_distance > GLOBAL_WAYPOINT_RADIUS)
    {
      return move_to_pose(final_local_pose, error);
    }

    std::vector<double> start_joints;
    {
      std::lock_guard<std::mutex> paths_lock(global_paths_mutex_);
      if (from != to) {
        start_joints = global_paths_[static_cast<std::size_t>(from)]
                                    [static_cast<std::size_t>(to)].start_joints;
      } else {
        start_joints = global_waypoint_joints_[static_cast<std::size_t>(from)];
      }
    }

    RCLCPP_INFO(
      get_logger(), "Global route selected: waypoint %d -> waypoint %d (%.3f m, %.3f m)",
      from, to, current_distance, target_distance);

    if (!move_to_joint_waypoint(start_joints, error)) {
      return false;
    }

    if (from != to) {
      if (!execute_cached_global_path(
          static_cast<std::size_t>(from), static_cast<std::size_t>(to), error))
      {
        // A stale/failed cached edge must not be executed. Revert to the
        // existing collision-aware online plan for this goal.
        RCLCPP_WARN(get_logger(), "Using online OMPL fallback: %s", error.c_str());
        error.clear();
        return move_to_pose(final_local_pose, error);
      }
    }

    // This last short segment is local approach motion, not part of the cached
    // global transfer. MOVE_PICK/MOVE_PLACE still perform their original LIN
    // approach and LIN retraction after reaching this pose.
    return move_to_local_pose_ptp(final_local_pose, error);
  }

  // The arm configurations (joint values) that put the tool at @p target (in
  // base), the one that moves the arm least from @p current first. The first
  // IK solve starts from the current joints, the others from random ones, so
  // the arm's other shapes are found too: the nearest can be blocked (e.g.
  // upper arm in a safety box). Each joint is turned by whole turns to the
  // value nearest its current one: the same angle 360 deg further round looks
  // identical but winds the cables. Empty if no solve succeeds
  std::vector<std::vector<double>> ik_solutions_nearest_first(
    const geometry_msgs::msg::Pose & target,
    const moveit::core::RobotState & current)
  {
    moveit::core::RobotState seed(current);
    seed.updateLinkTransforms();

    const auto * group = seed.getJointModelGroup(move_group_->getName());
    if (!group) {
      RCLCPP_ERROR(get_logger(), "IK failed: planning group '%s' not found", move_group_->getName().c_str());
      return {};
    }

    const auto & joints = group->getActiveJointModels();
    std::vector<double> start;
    seed.copyJointGroupPositions(group, start);

    const auto & p = target.position;
    const auto & o = target.orientation;
    const Eigen::Isometry3d in_base =
      Eigen::Translation3d(p.x, p.y, p.z) *
      Eigen::Quaterniond(o.w, o.x, o.y, o.z).normalized();
    const Eigen::Isometry3d in_model = seed.getFrameTransform("base") * in_base;

    // Each entry stores the movement/posture cost and its joint vector.
    std::vector<std::pair<double, std::vector<double>>> found;
    std::size_t ik_failures = 0;
    std::size_t bounds_rejections = 0;
    std::size_t posture_rejections = 0;
    std::size_t scene_rejections = 0;

    for (int i = 0; i < IK_SOLVES; ++i) {
      moveit::core::RobotState state(seed);
      if (i > 0) {
        state.setToRandomPositions(group);
      }

      if (!state.setFromIK(
          group, in_model, move_group_->getEndEffectorLink(), IK_TIMEOUT))
      {
        ++ik_failures;
        continue;
      }

      std::vector<double> q;
      state.copyJointGroupPositions(group, q);
      double travel = 0.0;

      for (std::size_t j = 0; j < q.size(); ++j) {
        const double nearest = start[j] + std::remainder(q[j] - start[j], 2.0 * M_PI);
        const auto & bounds = joints[j]->getVariableBounds()[0];
        if (!bounds.position_bounded_ ||
            (nearest >= bounds.min_position_ && nearest <= bounds.max_position_))
        {
          q[j] = nearest;
        }

        const bool wrist = joints[j]->getName().find("wrist_") != std::string::npos;
        travel += (wrist ? WRIST_JOINT_WEIGHT : 1.0) * std::abs(q[j] - start[j]);
      }

      // Evaluate exactly the joint vector that will be returned.
      state.setJointGroupPositions(group, q);
      state.update();

      if (!state.satisfiesBounds(group)) {
        ++bounds_rejections;
        continue;
      }

      const double posture = posture_penalty(state);
      if (!std::isfinite(posture)) {
        ++posture_rejections;
        continue;
      }
      travel += posture;

      // Random seeds often converge to the same IK branch. Deduplicate before
      // making an expensive service round trip to MoveIt's state validator.
      const bool seen = std::any_of(
        found.begin(), found.end(), [&q](const auto & candidate) {
          for (std::size_t j = 0; j < q.size(); ++j) {
            if (std::abs(candidate.second[j] - q[j]) > 1e-3) {
              return false;
            }
          }
          return true;
        });
      if (seen) {
        continue;
      }

      std::string collision_reason;
      if (!is_robot_state_valid(state, collision_reason)) {
        ++scene_rejections;
        RCLCPP_DEBUG(
          get_logger(), "Rejected IK candidate %d by MoveIt: %s",
          i, collision_reason.c_str());
        continue;
      }

      found.emplace_back(travel, q);
    }

    std::sort(
      found.begin(), found.end(),
      [](const auto & a, const auto & b) {return a.first < b.first;});

    std::vector<std::vector<double>> solutions;
    solutions.reserve(found.size());
    for (auto & candidate : found) {
      solutions.push_back(std::move(candidate.second));
    }

    RCLCPP_INFO(
      get_logger(),
      "IK summary: attempts=%d, IK failures=%zu, bounds rejects=%zu, "
      "posture rejects=%zu, scene rejects=%zu, safe solutions=%zu",
      IK_SOLVES, ik_failures, bounds_rejections, posture_rejections,
      scene_rejections, solutions.size());
    return solutions;
  }

  // Generates optimised non-Cartesian motion
  bool move_to_pose(
    const geometry_msgs::msg::PoseStamped & target,
    std::string & error)
  {
    std::lock_guard<std::mutex> motion_lock(move_group_mutex_);
    const std::uint64_t planning_generation = scene_generation_.load();
    move_group_->setPoseReferenceFrame("base");
    move_group_->setStartStateToCurrentState();
    move_group_->clearPoseTargets();

    const auto current_state = move_group_->getCurrentState(WAIT_TIME);
    if (!current_state) {
      error = "Current robot state unavailable";
      return false;
    }

    // Moves to the nearest arm configuration MoveIt can plan to, so the arm
    // keeps its shape whenever it can instead of flipping its elbow or winding
    // its wrist. (A pose target lets MoveIt pick any configuration: that swept
    // the whole arm round and wound the wrist a full turn.) If none can be
    // planned, the task manager retries the move via home
    const auto solutions = ik_solutions_nearest_first(target.pose, *current_state);
    if (solutions.empty()) {
      error = "No IK solution for the pose";
      return false;
    }

    // In order: the nearest configuration exactly; the nearest again, allowed
    // to finish up to JOINT_TOL_NEAR_OBSTACLE from it (it can just touch an
    // obstacle); then the other configurations, nearest first
    std::vector<std::pair<std::size_t, double>> options{   // (solution, joint tolerance)
      {0, JOINT_TOL}, {0, JOINT_TOL_NEAR_OBSTACLE}};
    for (std::size_t i = 1; i < solutions.size(); ++i) {
      options.emplace_back(i, JOINT_TOL);
    }

    MoveGroup::Plan plan;
    bool planned = false;
    for (std::size_t k = 0; k < options.size() && !planned; ++k) {
      const auto [solution, tolerance] = options[k];
      move_group_->setGoalJointTolerance(tolerance);
      move_group_->setJointValueTarget(solutions[solution]);
      // Retries, as a randomised planner can return a path that fails
      // MoveIt's final collision check while another attempt succeeds. A
      // blocked configuration (not collision checked until here) fails every time
      for (int attempt = 0; attempt < MAX_PLAN_RETRIES && !planned; ++attempt) {
        planned = static_cast<bool>(move_group_->plan(plan));
      }
      if (planned && k == 1) {
        RCLCPP_WARN(
          get_logger(), "Nearest arm configuration touches an obstacle; finishing up to %.3f rad "
          "per joint from it", JOINT_TOL_NEAR_OBSTACLE);
      } else if (planned && k > 1) {
        RCLCPP_WARN(
          get_logger(), "Nearest arm configuration blocked; using the next nearest (%zu of %zu)",
          solution + 1, solutions.size());
      }
    }
    move_group_->setGoalJointTolerance(JOINT_TOL);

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

    if (!begin_motion_if_scene_unchanged(planning_generation, error)) {
      move_group_->clearPoseTargets();
      return false;
    }
    AtomicFlagResetGuard motion_guard(executing_motion_);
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
    std::lock_guard<std::mutex> motion_lock(move_group_mutex_);
    const std::uint64_t planning_generation = scene_generation_.load();
    move_group_->setPoseReferenceFrame("base");
    move_group_->setStartStateToCurrentState();

    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(waypoint);

    moveit_msgs::msg::RobotTrajectory trajectory;

    const double fraction = move_group_->computeCartesianPath(
      waypoints, MAX_CARTESIAN_STEP, 0.0, trajectory, true);

    if (fraction < 0.999) {
      error = "Cartesian path incomplete; fraction = " +
        std::to_string(fraction);
      return false;
    }

    if (cancel_requested_.load()) {
      error = "Cartesian motion cancelled before trajectory execution";
      return false;
    }

    if (!begin_motion_if_scene_unchanged(planning_generation, error)) {
      return false;
    }
    AtomicFlagResetGuard motion_guard(executing_motion_);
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

    if (!magnet_client_->wait_for_service(
        std::chrono::seconds(WAIT_TIME)))
    {
      RCLCPP_ERROR(get_logger(), "Service /set_magnet unavailable");
      return false;
    }

    auto request = std::make_shared<SetMagnet::Request>();
    request->strength_percent = strength_percent;

    auto future = magnet_client_->async_send_request(request);

    if (future.wait_for(std::chrono::seconds(WAIT_TIME)) !=
        std::future_status::ready)
    {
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

    // Updates the strength continuously published by the timer
    current_magnet_strength_.store(strength_percent);

    RCLCPP_INFO(
      get_logger(), "Magnet strength set to %.1f%%",
      static_cast<double>(strength_percent));

    return true;
  }

  // Converts a desired custom end-effector tip pose into the equivalent tool0 pose
  geometry_msgs::msg::Pose calculate_tool0_pose(
    const geometry_msgs::msg::Pose & end_effector_pose)
  {
    geometry_msgs::msg::Pose tool0_pose = end_effector_pose;

    const auto & q = end_effector_pose.orientation;

    // Determines the local +z axis of the end effector in the base frame
    const double zx = 2.0 * (q.x * q.z + q.w * q.y);
    const double zy = 2.0 * (q.y * q.z - q.w * q.x);
    const double zz = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);

    // Calculates the corresponding tool0 position
    tool0_pose.position.x -= EE_OFFSET_Z * zx;
    tool0_pose.position.y -= EE_OFFSET_Z * zy;
    tool0_pose.position.z -= EE_OFFSET_Z * zz;

    return tool0_pose;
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
    RCLCPP_INFO(
      node->get_logger(),
      "Manipulator ready; global waypoint trajectories are being pre-planned in the background");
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