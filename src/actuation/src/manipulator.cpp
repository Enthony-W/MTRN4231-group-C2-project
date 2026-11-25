#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstddef>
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
#include "std_msgs/msg/string.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "custom_interfaces/action/manipulate.hpp"
#include "custom_interfaces/srv/set_magnet.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit/planning_scene_interface/planning_scene_interface.h"
#include "moveit/robot_state/conversions.h"
#include "moveit/robot_state/robot_state.h"
#include "moveit_msgs/msg/collision_object.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_state_validity.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometric_shapes/shape_operations.h"
#include "geometric_shapes/shape_messages.h"
#include "shape_msgs/msg/mesh.hpp"
#include "boost/variant/get.hpp"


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
constexpr double VEL_FACTOR{0.1};
constexpr double ACCEL_FACTOR{0.1};
constexpr double MAX_CARTESIAN_STEP{0.005};
// Reject sudden joint-space branch changes while following a Cartesian line.
constexpr double CARTESIAN_JUMP_THRESHOLD{2.0};
constexpr double POSE_UPDATE_POSITION_THRESHOLD{0.01};       // metres
constexpr double POSE_UPDATE_ORIENTATION_THRESHOLD{0.034906585}; // 2 degrees

// The elbow (forearm_link origin) must never be more than 250 mm below
// any wrist joint. Check against the highest wrist joint for a conservative
// interpretation of "below the wrist joints".
constexpr double MAX_ELBOW_BELOW_WRIST{0.250};                // metres
constexpr double POSTURE_SAMPLE_STEP_RAD{0.002};             // joint-space validation spacing
constexpr double POSTURE_VIOLATION_EPSILON{1e-5};             // metres
constexpr double HOME_POSE_POSITION_TOLERANCE{0.015};        // metres
constexpr double HOME_POSE_ORIENTATION_TOLERANCE{0.05};      // radians

constexpr std::array<const char *, 6> HOME_JOINT_NAMES{
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
constexpr std::array<double, 6> HOME_JOINT_DEGREES{
    11.98, -103.58, 72.24, -58.71, -90.0, 101.98};

// Soft posture preferences, expressed in the base frame. These are starting
// values and should be tuned against the actual UR5e cell geometry.
constexpr double SOFT_ARM_HEIGHT_Z{0.75};
constexpr double ARM_HEIGHT_PENALTY_WEIGHT{35.0};
constexpr double WRIST_JOINT_WEIGHT{4.0};
constexpr double WRIST_DELTA_SQUARED_WEIGHT{2.0};

// Compare at most three successful online plans. Subsequent candidate receives
// a short, two-attempt planning budget so trajectory scoring does not
// substantially increase the normal planning time.
constexpr std::size_t MAX_TRAJECTORY_CANDIDATES{3};
constexpr double COMPARISON_PLAN_TIME{0.5};
constexpr int COMPARISON_PLAN_ATTEMPTS{2};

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
constexpr double EE_OFFSET_Z{0.13};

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
        // Collision objects go to MoveIt through one long-lived client in its own
        // callback group, so a call made from a subscription callback is answered
        // on another executor thread (see apply_collision_objects)
        scene_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        apply_scene_client_ = create_client<moveit_msgs::srv::ApplyPlanningScene>(
            "/apply_planning_scene", rmw_qos_profile_services_default, scene_callback_group_);
        magnet_strength_publisher_ = create_publisher<std_msgs::msg::Float32>("/magnet_strength", 10);
        // One JSON line per planned move (control panel Planner tab), latched
        plan_status_publisher_ = create_publisher<std_msgs::msg::String>(
            "/manipulator/plan_status", rclcpp::QoS(1).transient_local());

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

        // The magnet can be switched off without this node (task manager ABORT,
        // control panel Off): follow the gripper's state so /magnet_strength (RViz)
        // shows it off. Only between goals, so a goal's own setting is never undone.
        gripper_state_subscriber_ = create_subscription<std_msgs::msg::Float32>(
            "/gripper/state", rclcpp::QoS(10),
            [this](std_msgs::msg::Float32::SharedPtr msg) {
                if (!busy_.load() && msg->data >= 0.0F && msg->data < 0.5F) {
                    current_magnet_strength_.store(0.0F);
                }
            });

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
    rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedPtr state_validity_client_;
    rclcpp::CallbackGroup::SharedPtr scene_callback_group_;
    rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr apply_scene_client_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr magnet_strength_publisher_;

    // What the last move_to_pose / move_cartesian did, for /manipulator/plan_status
    struct PlanReport
    {
        std::string kind;                 // "pose" (MoveIt plan) or "line" (Cartesian)
        std::chrono::steady_clock::time_point start;
        double plan_s{-1.0};              // planning time, until execution began
        std::size_t ik_solutions{0};
        std::size_t chosen{0};            // 1-based IK candidate executed, 0 = none
        std::size_t primary{0};
        double primary_cost{std::numeric_limits<double>::quiet_NaN()};
        std::size_t comparison{0};        // 0 = no comparison planned
        bool comparison_planned{false};
        double comparison_cost{std::numeric_limits<double>::quiet_NaN()};
        bool relaxed_tolerance{false};
        double fraction{-1.0};            // Cartesian only
    };
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr plan_status_publisher_;
    PlanReport report_;
    std::string report_goal_;
    std::string report_stage_;
    std::uint64_t plans_ok_{0};
    std::uint64_t plans_failed_{0};

    rclcpp::TimerBase::SharedPtr magnet_strength_timer_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr gripper_state_subscriber_;
    std::atomic<float> current_magnet_strength_{0.0F};

    std::atomic<bool> ready_{false};
    std::atomic<bool> busy_{false};
    std::atomic<bool> cancel_requested_{false};

    std::thread worker_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr tray_pose_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr storage_bin_pose_subscriber_;

    // Cached collision meshes, loaded once during MoveIt initialisation
    shape_msgs::msg::Mesh tray_mesh_;
    shape_msgs::msg::Mesh storage_bin_mesh_;

    // Latest received poses
    geometry_msgs::msg::PoseStamped tray_pose_;
    geometry_msgs::msg::PoseStamped storage_bin_pose_;

    // Last poses applied to the collision scene, used to filter small pose noise.
    geometry_msgs::msg::PoseStamped last_applied_tray_pose_;
    geometry_msgs::msg::PoseStamped last_applied_storage_pose_;

    bool has_tray_pose_{false};
    bool has_storage_bin_pose_{false};
    bool has_applied_tray_pose_{false};
    bool has_applied_storage_pose_{false};
    bool collision_meshes_loaded_{false};

    std::mutex collision_scene_mutex_;

    struct AtomicFlagResetGuard
    {
        explicit AtomicFlagResetGuard(std::atomic<bool> & flag_ref) : flag(flag_ref) {}
        ~AtomicFlagResetGuard() {flag.store(false);}
        std::atomic<bool> & flag;
    };

    std::mutex move_group_mutex_;
    std::atomic<std::uint64_t> scene_generation_{0};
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
    // Switch (control panel): /workspace_guard/enable in, /workspace_guard/active
    // out (latched). Off = the guard's messages are ignored and never stop the arm
    std::atomic<bool> guard_active_{true};
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr guard_enable_subscriber_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr guard_active_publisher_;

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
            ~BusyResetGuard()
            {
                busy.store(false);
            }
        };
        BusyResetGuard busy_reset{busy_};

        auto result = std::make_shared<Manipulate::Result>();
        auto feedback = std::make_shared<Manipulate::Feedback>();

        const auto goal = goal_handle->get_goal();

        auto cancelled = [this, &goal_handle]() {
            return goal_handle->is_canceling() || cancel_requested_.load();
            };

        auto publish_stage = [&](const std::string & stage, float progress) {
            feedback->current_stage = stage;
            report_stage_ = stage;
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
                // Cancel = operator ABORT: never leave the magnet on
                if (!set_magnet_strength(0.0F)) {
                    RCLCPP_ERROR(get_logger(), "Goal cancelled but the magnet could not be switched off");
                }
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
            report_goal_ = is_pick ? "pick" : is_place ? "place" : "move";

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

                if (!move_to_pose(target_tool0, error)) {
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

            if (!move_to_pose(approach_tool0, error)) {
                stop_action("Approach failed: " + error);
                return;
            }

            if (cancelled()) {
                stop_action("Goal cancelled at approach pose");
                return;
            }

            // Moves in a straight line from approach to target.
            // Collision checking is deliberately disabled for this Cartesian
            // segment, as requested. The independent elbow/wrist separation,
            // arm-height, joint-jump, cancellation, and workspace-scene guards
            // remain active; physical collision avoidance is not provided here.
            publish_stage("LINEAR_APPROACH", 0.4F);

            if (!move_cartesian(target_tool0.pose, error, false)) {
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

            // MoveIt collision checking is disabled for the linear retract as
            // well as the linear approach. Independent posture and workspace
            // guards remain active, but neither Cartesian segment is protected
            // against contact with environment collision objects.
            if (!move_cartesian(approach_tool0.pose, error, false)) {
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
                set_magnet_strength(0.0F);   // cancel = operator ABORT: magnet off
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

        if (!apply_collision_objects({object})) {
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

    // Adds/updates collision objects in MoveIt's planning scene and waits for
    // MoveIt to confirm. Replaces a PlanningSceneInterface made per call: that
    // creates a new client each time and calls straight away, and when MoveIt's
    // reply goes out before the new client is discovered it is lost ("failed to
    // send response to /apply_planning_scene (timeout)") and the call never
    // returns. Here the client lives as long as the node, and an unanswered
    // request is sent again.
    bool apply_collision_objects(const std::vector<moveit_msgs::msg::CollisionObject> & objects)
    {
        if (!apply_scene_client_->wait_for_service(std::chrono::seconds(10))) {
            RCLCPP_ERROR(get_logger(), "MoveIt /apply_planning_scene service is unavailable");
            return false;
        }
        auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
        request->scene.is_diff = true;
        request->scene.robot_state.is_diff = true;
        request->scene.world.collision_objects = objects;
        for (int attempt = 1; attempt <= 3 && rclcpp::ok(); ++attempt) {
            auto future = apply_scene_client_->async_send_request(request);
            if (future.wait_for(std::chrono::seconds(3)) == std::future_status::ready) {
                return future.get()->success;
            }
            apply_scene_client_->remove_pending_request(future);
            RCLCPP_WARN(
                get_logger(), "No reply from /apply_planning_scene (attempt %d/3), sending again", attempt);
        }
        return false;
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

        if (!apply_collision_objects(objects)) {
            throw std::runtime_error(
                "Failed to apply safety collision objects to the MoveIt planning scene");
        }

        RCLCPP_INFO(
            get_logger(),
            "Applied software safety collision objects in base frame; hard z ceiling at %.2f m",
            HARD_ARM_HEIGHT_Z);
    }

    // Determines whether a pose update is large enough to justify rebuilding
    // collision geometry. Quaternion sign is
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
        if (std::sqrt(dx * dx + dy * dy + dz * dz) > POSE_UPDATE_POSITION_THRESHOLD) {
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
        return angle > POSE_UPDATE_ORIENTATION_THRESHOLD;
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

    // What touches in a pose: "a <-> b (2.1 mm), c <-> d (0.4 mm)", or "" if
    // MoveIt says the pose is fine. ok = false when MoveIt could not be asked.
    std::string contacts_in(const moveit::core::RobotState & state, bool & ok)
    {
        ok = false;
        if (!state_validity_client_ || !state_validity_client_->service_is_ready()) {
            return "";
        }
        auto request = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
        moveit::core::robotStateToRobotStateMsg(state, request->robot_state);
        request->group_name = move_group_->getName();
        auto future = state_validity_client_->async_send_request(request);
        if (future.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
            return "";
        }
        ok = true;
        const auto response = future.get();
        if (response->valid) {
            return "";
        }
        // one entry per pair of bodies, deepest contact
        std::vector<std::pair<std::string, double>> pairs;
        for (const auto & c : response->contacts) {
            std::string a = c.contact_body_1, b = c.contact_body_2;
            if (b < a) {std::swap(a, b);}
            const std::string pair = a + " <-> " + b;
            auto it = std::find_if(pairs.begin(), pairs.end(),
                [&pair](const auto & p) {return p.first == pair;});
            if (it == pairs.end()) {
                pairs.emplace_back(pair, std::abs(c.depth));
            } else {
                it->second = std::max(it->second, std::abs(c.depth));
            }
        }
        if (pairs.empty()) {
            return "invalid pose (no contact given: joint limits or a path constraint)";
        }
        std::string out;
        for (std::size_t i = 0; i < pairs.size() && i < 3; ++i) {
            char depth[32];
            std::snprintf(depth, sizeof(depth), " (%.1f mm)", pairs[i].second * 1000.0);
            out += (i ? ", " : "") + pairs[i].first + depth;
        }
        return out;
    }

    // After a straight move stopped short: plans the same line again without
    // collision checking and asks MoveIt what the first blocked step touches.
    // Returns " (stopped 8 mm short: magnet_holder <-> bin_rack (1.2 mm))" etc.
    std::string describe_cartesian_block(
        const geometry_msgs::msg::Pose & waypoint, double fraction)
    {
        const auto current = move_group_->getCurrentState(WAIT_TIME);
        if (!current) {
            return "";
        }
        std::vector<geometry_msgs::msg::Pose> waypoints{waypoint};
        moveit_msgs::msg::RobotTrajectory free_path;
        const double free_fraction = move_group_->computeCartesianPath(
            waypoints, MAX_CARTESIAN_STEP, CARTESIAN_JUMP_THRESHOLD, free_path, false);
        const auto & names = free_path.joint_trajectory.joint_names;
        const auto & points = free_path.joint_trajectory.points;
        if (points.size() < 2) {
            return " (the arm cannot follow this line at all: no IK along it)";
        }

        std::string link = move_group_->getEndEffectorLink();
        if (link.empty()) {link = "tool0";}
        moveit::core::RobotState state(*current);
        auto tip_at = [&](std::size_t i) {
            state.setVariablePositions(names, points[i].positions);
            state.update();
            return Eigen::Vector3d(state.getGlobalLinkTransform(link).translation());
            };
        const Eigen::Vector3d start = tip_at(0);
        const double length = (tip_at(points.size() - 1) - start).norm();
        char text[96];
        std::snprintf(text, sizeof(text), " (stopped %.0f mm short of the %.0f mm line",
            (1.0 - fraction) * length * 1000.0, length * 1000.0);
        std::string out = text;

        if (free_fraction < 0.999) {
            std::snprintf(text, sizeof(text), "%.0f%%", free_fraction * 100.0);
            return out + "; even ignoring collisions the arm only reaches " + text +
                " of it: out of reach / joint limits)";
        }
        // first blocked step: just after where the collision-checked path ended
        const std::size_t steps = points.size() - 1;
        std::size_t first = static_cast<std::size_t>(std::floor(fraction * steps));
        for (std::size_t i = first; i < points.size() && i < first + 6; ++i) {
            state.setVariablePositions(names, points[i].positions);
            state.update();
            bool asked = false;
            const std::string touching = contacts_in(state, asked);
            if (!asked) {
                return out + "; /check_state_validity did not answer)";
            }
            if (!touching.empty()) {
                std::snprintf(text, sizeof(text), "; at %.0f mm along: ",
                    (tip_at(i) - start).norm() * 1000.0);
                return out + text + touching + ")";
            }
        }
        return out + "; no contact found near there - IK jump or scene changed)";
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

        guard_active_.store(enabled);
        if (!enabled) {
            RCLCPP_WARN(
                get_logger(), "Workspace guard OFF (workspace_guard_enabled:=false; the control "
                "panel can switch it on)");
        }

        // Own callback group so a stop is never queued behind other callbacks
        guard_callback_group_ = create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions options;
        options.callback_group = guard_callback_group_;

        // On/off switch from the control panel; the current state is latched on
        // /workspace_guard/active for the panel and the task manager
        guard_active_publisher_ = create_publisher<std_msgs::msg::Bool>(
            "/workspace_guard/active", rclcpp::QoS(1).reliable().transient_local());
        guard_enable_subscriber_ = create_subscription<std_msgs::msg::Bool>(
            "/workspace_guard/enable", 10,
            [this](const std_msgs::msg::Bool::SharedPtr message) {
                if (guard_active_.exchange(message->data) != message->data) {
                    if (message->data) {
                        RCLCPP_WARN(get_logger(), "Workspace guard switched ON by the operator");
                    } else {
                        RCLCPP_WARN(
                            get_logger(), "Workspace guard switched OFF by the operator - the arm will "
                            "move even with a person in the work area");
                    }
                }
                publish_guard_active();
                evaluate_workspace_guard();
            },
            options);
        publish_guard_active();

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

        if (guard_required_ && enabled) {
            set_safety_stop(true, "waiting for the workspace guard on " + topic);
        }
        RCLCPP_INFO(
            get_logger(), "Workspace guard listening on %s (required: %s, timeout %.2f s)",
            topic.c_str(), guard_required_ ? "yes" : "no", guard_timeout_s_);
    }

    void publish_guard_active()
    {
        std_msgs::msg::Bool msg;
        msg.data = guard_active_.load();
        guard_active_publisher_->publish(msg);
    }

    void evaluate_workspace_guard()
    {
        if (!guard_active_.load()) {
            set_safety_stop(false, "workspace guard switched off");
            return;
        }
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

    // Records a collision-scene change so plans made against an older scene
    // cannot be executed. Any motion already in progress is stopped.
    void note_collision_scene_change(const char * source)
    {
        scene_generation_.fetch_add(1);
        RCLCPP_INFO(
            get_logger(), "Collision scene updated by %s", source);

        if (executing_motion_.load() && move_group_) {
            move_group_->stop();
        }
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
                note_collision_scene_change("tray");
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
                note_collision_scene_change("storage-bin-rack");
            }
        }
    }

    double maximum_arm_link_height_in_base(
        moveit::core::RobotState & state) const
    {
        // These helpers are called with copied/current states that may carry
        // dirty transform caches (notably immediately after getCurrentState()).
        // Update link transforms before using the const transform accessors.
        state.updateLinkTransforms();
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

    // Positive value is the amount by which the elbow is too far below the
    // highest wrist-joint origin. Infinity indicates a missing model link.
    double elbow_below_wrist_violation(
        moveit::core::RobotState & state) const
    {
        // trajectory_cost() evaluates the start state before its first
        // interpolation step; it must not assume the copied state is clean.
        state.updateLinkTransforms();
        const auto model = state.getRobotModel();
        const auto * elbow_link = model->getLinkModel("forearm_link");
        const auto * wrist_1 = model->getLinkModel("wrist_1_link");
        const auto * wrist_2 = model->getLinkModel("wrist_2_link");
        const auto * wrist_3 = model->getLinkModel("wrist_3_link");
        if (!elbow_link || !wrist_1 || !wrist_2 || !wrist_3) {
            return std::numeric_limits<double>::infinity();
        }

        const Eigen::Isometry3d model_to_base = state.getFrameTransform("base").inverse();
        const double elbow_z =
            (model_to_base * state.getGlobalLinkTransform("forearm_link")).translation().z();
        const double wrist_1_z =
            (model_to_base * state.getGlobalLinkTransform("wrist_1_link")).translation().z();
        const double wrist_2_z =
            (model_to_base * state.getGlobalLinkTransform("wrist_2_link")).translation().z();
        const double wrist_3_z =
            (model_to_base * state.getGlobalLinkTransform("wrist_3_link")).translation().z();
        const double highest_wrist_z = std::max({wrist_1_z, wrist_2_z, wrist_3_z});

        return std::max(0.0, highest_wrist_z - elbow_z - MAX_ELBOW_BELOW_WRIST);
    }

    double soft_posture_penalty(moveit::core::RobotState & state) const
    {
        state.updateLinkTransforms();
        double penalty = 0.0;
        const double maximum_arm_z = maximum_arm_link_height_in_base(state);
        if (!std::isfinite(maximum_arm_z) || maximum_arm_z >= HARD_ARM_HEIGHT_Z) {
            return std::numeric_limits<double>::infinity();
        }

        if (maximum_arm_z > SOFT_ARM_HEIGHT_Z) {
            const double d = maximum_arm_z - SOFT_ARM_HEIGHT_Z;
            penalty += ARM_HEIGHT_PENALTY_WEIGHT * d * d;
        }
        return penalty;
    }

    // Endpoint/IK configurations must satisfy the elbow-to-wrist constraint.
    double posture_penalty(moveit::core::RobotState & state) const
    {
        state.updateLinkTransforms();
        const double violation = elbow_below_wrist_violation(state);
        if (!std::isfinite(violation) || violation > POSTURE_VIOLATION_EPSILON) {
            return std::numeric_limits<double>::infinity();
        }
        return soft_posture_penalty(state);
    }

    // Scores the complete trajectory, checking interpolated joint states rather
    // than just sparse trajectory waypoints. If the measured start posture is
    // already outside the elbow/wrist limit, only monotonic recovery is allowed.
    double trajectory_cost(
        const moveit_msgs::msg::RobotTrajectory & trajectory,
        const moveit::core::RobotState & start_state) const
    {
        const auto & joint_trajectory = trajectory.joint_trajectory;
        if (joint_trajectory.points.empty() || joint_trajectory.joint_names.empty()) {
            return std::numeric_limits<double>::infinity();
        }

        moveit::core::RobotState state(start_state);
        // A copied RobotState can preserve dirty-link-transform flags from the
        // live state monitor. The first posture query occurs before any joint
        // interpolation, so explicitly refresh transforms here. Without this,
        // Humble's const getGlobalLinkTransform() can assert on dirty caches.
        state.updateLinkTransforms();

        std::vector<double> previous_positions;
        previous_positions.reserve(joint_trajectory.joint_names.size());
        try {
            for (const auto & joint_name : joint_trajectory.joint_names) {
                previous_positions.push_back(state.getVariablePosition(joint_name));
            }
        } catch (const std::exception & e) {
            RCLCPP_WARN(
                get_logger(), "Cannot score trajectory joint state: %s", e.what());
            return std::numeric_limits<double>::infinity();
        }

        const double initial_violation = elbow_below_wrist_violation(state);
        if (!std::isfinite(initial_violation)) {
            return std::numeric_limits<double>::infinity();
        }
        const bool recovering_existing_violation =
            initial_violation > POSTURE_VIOLATION_EPSILON;
        double previous_violation = initial_violation;
        double final_violation = initial_violation;
        double cost = 0.0;

        for (const auto & point : joint_trajectory.points) {
            if (point.positions.size() != joint_trajectory.joint_names.size()) {
                return std::numeric_limits<double>::infinity();
            }

            double maximum_delta = 0.0;
            for (std::size_t j = 0; j < point.positions.size(); ++j) {
                if (!std::isfinite(point.positions[j])) {
                    return std::numeric_limits<double>::infinity();
                }
                maximum_delta = std::max(
                    maximum_delta, std::abs(point.positions[j] - previous_positions[j]));
            }

            const std::size_t samples = std::max<std::size_t>(
                1, static_cast<std::size_t>(
                    std::ceil(maximum_delta / POSTURE_SAMPLE_STEP_RAD)));

            for (std::size_t sample = 1; sample <= samples; ++sample) {
                const double alpha = static_cast<double>(sample) /
                    static_cast<double>(samples);
                for (std::size_t j = 0; j < point.positions.size(); ++j) {
                    const double interpolated = previous_positions[j] +
                        alpha * (point.positions[j] - previous_positions[j]);
                    state.setVariablePosition(joint_trajectory.joint_names[j], interpolated);
                }
                state.updateLinkTransforms();

                const double maximum_arm_z = maximum_arm_link_height_in_base(state);
                if (!std::isfinite(maximum_arm_z) || maximum_arm_z >= HARD_ARM_HEIGHT_Z) {
                    return std::numeric_limits<double>::infinity();
                }

                const double violation = elbow_below_wrist_violation(state);
                if (!std::isfinite(violation)) {
                    return std::numeric_limits<double>::infinity();
                }
                if (!recovering_existing_violation) {
                    if (violation > POSTURE_VIOLATION_EPSILON) {
                        return std::numeric_limits<double>::infinity();
                    }
                } else if (violation > previous_violation + POSTURE_VIOLATION_EPSILON) {
                    return std::numeric_limits<double>::infinity();
                }
                previous_violation = violation;
                final_violation = violation;

                const double posture = soft_posture_penalty(state);
                if (!std::isfinite(posture)) {
                    return std::numeric_limits<double>::infinity();
                }
                cost += posture / static_cast<double>(samples);
            }

            for (std::size_t j = 0; j < point.positions.size(); ++j) {
                const double delta = std::abs(point.positions[j] - previous_positions[j]);
                const bool wrist =
                    joint_trajectory.joint_names[j].find("wrist_") != std::string::npos;
                cost += (wrist ? WRIST_JOINT_WEIGHT : 1.0) * delta;
                if (wrist) {
                    cost += WRIST_DELTA_SQUARED_WEIGHT * delta * delta;
                }
                previous_positions[j] = point.positions[j];
            }

            if (!std::isfinite(cost)) {
                return std::numeric_limits<double>::infinity();
            }
        }

        // Do not allow an unrelated move to leave an already contorted arm in
        // essentially the same invalid posture and call it a successful plan.
        if (recovering_existing_violation &&
            final_violation >= initial_violation - 0.001) {
            return std::numeric_limits<double>::infinity();
        }
        return cost;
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

    // Plans online to ranked IK configurations, then compares at most two
    // successful trajectories using wrist-motion and posture costs.
    // Plans and executes a pose move, then reports it on /manipulator/plan_status
    bool move_to_pose(
        const geometry_msgs::msg::PoseStamped & target,
        std::string & error)
    {
        report_ = PlanReport{};
        report_.kind = "pose";
        report_.start = std::chrono::steady_clock::now();
        const bool ok = plan_and_move_to_pose(target, error);
        publish_plan_report(ok, error);
        return ok;
    }

    bool plan_and_move_to_pose(
        const geometry_msgs::msg::PoseStamped & target,
        std::string & error)
    {
        error.clear();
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

        // A PURE_MOVE whose tool0 pose matches the FK of the configured home
        // joint target is executed in joint space. This avoids selecting a
        // different inverse-kinematics branch that happens to share the pose.
        if (report_goal_ == "move") {
            std::vector<double> fixed_home_joints;
            std::string home_detection_error;
            if (pose_matches_fixed_home(
                    target.pose, *current_state, fixed_home_joints, home_detection_error))
            {
                RCLCPP_INFO(
                    get_logger(),
                    "Requested PURE_MOVE pose matches the configured home pose; using fixed joint target");
                report_.ik_solutions = 1;
                report_.primary = 1;
                report_.chosen = 1;
                const bool home_ok = plan_and_execute_joint_target(
                    fixed_home_joints, *current_state, planning_generation, error);
                move_group_->clearPoseTargets();
                return home_ok;
            }
            if (!home_detection_error.empty()) {
                error = "Unable to verify the configured home target: " + home_detection_error;
                return false;
            }
        }

        // IK candidates are already ranked by weighted joint displacement and
        // endpoint posture. The best candidate is planned with the normal budget.
        const auto solutions = ik_solutions_nearest_first(target.pose, *current_state);
        report_.ik_solutions = solutions.size();
        if (solutions.empty()) {
            error = "No IK solution for the pose";
            return false;
        }

        // Keep each comparison anchored to the same measured start state. The
        // secondary candidate has a deliberately smaller planning budget.
        auto plan_for_solution = [&](
            std::size_t solution_index,
            double joint_tolerance,
            double planning_time,
            int planning_attempts,
            int retries,
            MoveGroup::Plan & candidate_plan) -> bool
            {
                move_group_->setStartState(*current_state);
                move_group_->setGoalJointTolerance(joint_tolerance);
                move_group_->setPlanningTime(planning_time);
                move_group_->setNumPlanningAttempts(planning_attempts);

                if (!move_group_->setJointValueTarget(solutions[solution_index])) {
                    RCLCPP_WARN(
                        get_logger(), "MoveIt rejected IK candidate %zu as a joint target",
                        solution_index);
                    return false;
                }

                for (int attempt = 0; attempt < retries; ++attempt) {
                    if (cancel_requested_.load()) {
                        error = "Motion cancelled during pose planning";
                        return false;
                    }
                    if (scene_generation_.load() != planning_generation) {
                        error = "Collision scene changed during pose planning; discarding candidate trajectories";
                        return false;
                    }

                    if (move_group_->plan(candidate_plan)) {
                        // Do not score a plan if a pose callback changed the collision
                        // scene while MoveIt was generating it.
                        if (scene_generation_.load() != planning_generation) {
                            error = "Collision scene changed during pose planning; discarding candidate trajectories";
                            return false;
                        }
                        return true;
                    }
                }
                return false;
            };

        MoveGroup::Plan primary_plan;
        bool primary_planned = false;
        std::size_t primary_solution_index = 0;

        // Preserve the previous fallback order: try the nearest IK solution with
        // tight tolerance, then relaxed tolerance, then the remaining IK solutions.
        for (std::size_t i = 0; i < solutions.size() && !primary_planned; ++i) {
            primary_solution_index = i;
            primary_planned = plan_for_solution(
                i, JOINT_TOL, MAX_PLAN_TIME, MAX_PLAN_ATTEMPT,
                MAX_PLAN_RETRIES, primary_plan);

            if (!error.empty() || cancel_requested_.load()) {
                break;
            }

            if (!primary_planned && i == 0) {
                primary_planned = plan_for_solution(
                    i, JOINT_TOL_NEAR_OBSTACLE, MAX_PLAN_TIME, MAX_PLAN_ATTEMPT,
                    MAX_PLAN_RETRIES, primary_plan);
                if (primary_planned) {
                    report_.relaxed_tolerance = true;
                    RCLCPP_WARN(
                        get_logger(),
                        "Nearest arm configuration touches an obstacle; finishing up to %.3f rad per joint",
                        JOINT_TOL_NEAR_OBSTACLE);
                }
                if (!error.empty() || cancel_requested_.load()) {
                    break;
                }
            }

            if (!primary_planned && i > 0) {
                RCLCPP_WARN(
                    get_logger(),
                    "Nearest arm configuration blocked; trying IK candidate %zu of %zu",
                    i + 1, solutions.size());
            }
        }

        // Restore the normal MoveIt settings before scoring/execution and before
        // returning, so the short comparison budget cannot leak into later moves.
        move_group_->setGoalJointTolerance(JOINT_TOL);
        move_group_->setPlanningTime(MAX_PLAN_TIME);
        move_group_->setNumPlanningAttempts(MAX_PLAN_ATTEMPT);

        if (!error.empty()) {
            move_group_->clearPoseTargets();
            return false;
        }
        if (cancel_requested_.load()) {
            error = "Motion cancelled before trajectory execution";
            move_group_->clearPoseTargets();
            return false;
        }
        if (!primary_planned) {
            error = "MoveIt failed to plan to any collision-free IK configuration";
            move_group_->clearPoseTargets();
            return false;
        }

        double best_cost = trajectory_cost(primary_plan.trajectory_, *current_state);
        MoveGroup::Plan best_plan = primary_plan;
        bool have_valid_plan = std::isfinite(best_cost);
        report_.primary = primary_solution_index + 1;
        report_.primary_cost = best_cost;
        report_.chosen = have_valid_plan ? report_.primary : 0;

        if (have_valid_plan) {
            RCLCPP_INFO(
                get_logger(),
                "Trajectory candidate %zu cost: %.4f",
                primary_solution_index + 1, best_cost);
        } else {
            RCLCPP_WARN(
                get_logger(),
                "Rejecting trajectory for IK candidate %zu: it violates a hard posture/height constraint or is not scoreable",
                primary_solution_index + 1);
        }

        // Compare one additional, distinct IK configuration. A single short plan
        // attempt bounds the extra planning work; if it fails, the primary plan is
        // retained. Never compare two tolerance variants of the same IK solution.
        const std::size_t second_solution_index = primary_solution_index + 1;
        if (MAX_TRAJECTORY_CANDIDATES > 1 &&
            second_solution_index < solutions.size())
        {
            MoveGroup::Plan comparison_plan;
            const bool comparison_planned = plan_for_solution(
                second_solution_index, JOINT_TOL,
                COMPARISON_PLAN_TIME, COMPARISON_PLAN_ATTEMPTS,
                1, comparison_plan);
            report_.comparison = second_solution_index + 1;
            report_.comparison_planned = comparison_planned;

            // Restore the usual settings immediately after the bounded comparison.
            move_group_->setGoalJointTolerance(JOINT_TOL);
            move_group_->setPlanningTime(MAX_PLAN_TIME);
            move_group_->setNumPlanningAttempts(MAX_PLAN_ATTEMPT);

            if (!error.empty()) {
                move_group_->clearPoseTargets();
                return false;
            }

            if (comparison_planned) {
                const double comparison_cost =
                    trajectory_cost(comparison_plan.trajectory_, *current_state);
                report_.comparison_cost = comparison_cost;
                if (std::isfinite(comparison_cost)) {
                    RCLCPP_INFO(
                        get_logger(),
                        "Trajectory candidate %zu cost: %.4f",
                        second_solution_index + 1, comparison_cost);
                    if (!have_valid_plan || comparison_cost < best_cost) {
                        best_cost = comparison_cost;
                        best_plan = comparison_plan;
                        have_valid_plan = true;
                        report_.chosen = report_.comparison;
                        RCLCPP_INFO(
                            get_logger(),
                            "Selected trajectory candidate %zu (lowest wrist/posture cost)",
                            second_solution_index + 1);
                    }
                } else {
                    RCLCPP_WARN(
                        get_logger(),
                        "Rejecting comparison trajectory for IK candidate %zu: it violates a hard posture/height constraint or is not scoreable",
                        second_solution_index + 1);
                }
            } else if (error.empty()) {
                RCLCPP_DEBUG(
                    get_logger(),
                    "Secondary trajectory comparison did not produce a plan; retaining the primary candidate");
            }
        }

        if (!have_valid_plan) {
            error = "MoveIt produced no trajectory satisfying the hard posture/height constraints";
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

        report_.plan_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - report_.start).count();
        AtomicFlagResetGuard motion_guard(executing_motion_);
        const bool executed = static_cast<bool>(move_group_->execute(best_plan));
        move_group_->clearPoseTargets();

        if (!executed) {
            error = "MoveIt failed to execute the selected pose plan";
            return false;
        }

        return true;
    }

    // Build the fixed UR5e home state by named joint variables. Named variables
    // avoid relying on the planning group's internal joint ordering.
    bool make_fixed_home_state(
        const moveit::core::RobotState & current_state,
        moveit::core::RobotState & home_state,
        std::vector<double> & joint_values,
        std::string & error) const
    {
        const auto model = current_state.getRobotModel();
        const auto * group = current_state.getJointModelGroup(move_group_->getName());
        if (!group) {
            error = "planning group '" + move_group_->getName() + "' is unavailable";
            return false;
        }

        for (std::size_t i = 0; i < HOME_JOINT_NAMES.size(); ++i) {
            const std::string joint_name = HOME_JOINT_NAMES[i];
            if (!model->hasJointModel(joint_name)) {
                error = "robot model does not contain joint variable '" + joint_name + "'";
                return false;
            }
            home_state.setVariablePosition(
                joint_name, HOME_JOINT_DEGREES[i] * M_PI / 180.0);
        }
        home_state.update();
        if (!home_state.satisfiesBounds(group)) {
            error = "configured home joint angles are outside the robot's joint limits";
            return false;
        }

        joint_values.clear();
        home_state.copyJointGroupPositions(group, joint_values);
        if (joint_values.size() != HOME_JOINT_NAMES.size()) {
            error = "planning group does not contain exactly the six expected UR5e joints";
            return false;
        }
        error.clear();
        return true;
    }

    // target is the converted tool0 pose in base. Home is recognised by FK,
    // not by hard-coded XYZ/RPY values, so changes to the robot description
    // and tool mounting are reflected in the comparison.
    bool pose_matches_fixed_home(
        const geometry_msgs::msg::Pose & target,
        const moveit::core::RobotState & current_state,
        std::vector<double> & home_joint_values,
        std::string & error) const
    {
        moveit::core::RobotState home_state(current_state);
        if (!make_fixed_home_state(
                current_state, home_state, home_joint_values, error)) {
            return false;
        }
        if (!current_state.getRobotModel()->getLinkModel("tool0")) {
            error = "robot model does not contain link 'tool0'";
            return false;
        }

        const Eigen::Isometry3d model_to_base = current_state.getFrameTransform("base").inverse();
        const Eigen::Isometry3d expected =
            model_to_base * home_state.getGlobalLinkTransform("tool0");
        const Eigen::Vector3d requested_position(
            target.position.x, target.position.y, target.position.z);
        const Eigen::Quaterniond requested_orientation(
            target.orientation.w, target.orientation.x,
            target.orientation.y, target.orientation.z);
        if (!requested_position.allFinite() || requested_orientation.norm() < 1e-9) {
            error = "requested home comparison pose is invalid";
            return false;
        }
        const Eigen::Quaterniond expected_orientation(expected.rotation());
        const Eigen::Quaterniond requested_normalised = requested_orientation.normalized();
        const double position_error =
            (expected.translation() - requested_position).norm();
        const double orientation_dot = std::clamp(
            std::abs(expected_orientation.normalized().dot(requested_normalised)), 0.0, 1.0);
        const double orientation_error = 2.0 * std::acos(orientation_dot);

        error.clear();
        return position_error <= HOME_POSE_POSITION_TOLERANCE &&
            orientation_error <= HOME_POSE_ORIENTATION_TOLERANCE;
    }

    // Caller holds move_group_mutex_. This is deliberately a joint-space move:
    // the target is the unique configured home configuration, not an IK pose.
    bool plan_and_execute_joint_target(
        const std::vector<double> & joint_target,
        const moveit::core::RobotState & current_state,
        std::uint64_t planning_generation,
        std::string & error)
    {
        move_group_->setStartState(current_state);
        move_group_->setGoalJointTolerance(JOINT_TOL);
        move_group_->setPlanningTime(MAX_PLAN_TIME);
        move_group_->setNumPlanningAttempts(MAX_PLAN_ATTEMPT);
        if (!move_group_->setJointValueTarget(joint_target)) {
            error = "MoveIt rejected the configured home joint target";
            return false;
        }

        MoveGroup::Plan home_plan;
        bool planned = false;
        for (int attempt = 0; attempt < MAX_PLAN_RETRIES && !planned; ++attempt) {
            if (cancel_requested_.load()) {
                error = "Home motion cancelled during planning";
                return false;
            }
            if (scene_generation_.load() != planning_generation) {
                error = "Collision scene changed during home planning; refusing stale plan";
                return false;
            }
            planned = static_cast<bool>(move_group_->plan(home_plan));
        }
        if (!planned) {
            error = "MoveIt could not plan to the configured home joint angles";
            return false;
        }
        if (scene_generation_.load() != planning_generation) {
            error = "Collision scene changed during home planning; refusing stale plan";
            return false;
        }

        const double cost = trajectory_cost(home_plan.trajectory_, current_state);
        if (!std::isfinite(cost)) {
            error = "Home trajectory violates the elbow/wrist separation or arm-height constraint";
            return false;
        }
        if (cancel_requested_.load()) {
            error = "Home motion cancelled before execution";
            return false;
        }
        if (!begin_motion_if_scene_unchanged(planning_generation, error)) {
            return false;
        }

        report_.plan_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - report_.start).count();
        AtomicFlagResetGuard motion_guard(executing_motion_);
        const bool executed = static_cast<bool>(move_group_->execute(home_plan));
        if (!executed) {
            error = "MoveIt failed to execute the configured home joint trajectory";
            return false;
        }

        RCLCPP_INFO(
            get_logger(),
            "Reached fixed home joint target [11.98, -103.58, 72.24, -58.71, -90.00, 101.98] deg");
        return true;
    }

    // Generates straight-line Cartesian movement, reported on /manipulator/plan_status
    bool move_cartesian(
        const geometry_msgs::msg::Pose & waypoint,
        std::string & error,
        bool avoid_collisions = true)
    {
        report_ = PlanReport{};
        report_.kind = "line";
        report_.start = std::chrono::steady_clock::now();
        const bool ok = plan_and_move_cartesian(waypoint, error, avoid_collisions);
        publish_plan_report(ok, error);
        return ok;
    }

    // One JSON line: {"goal", "stage", "kind", "ok", "error", "plan_s", "total_s",
    // "ik_solutions", "chosen", "primary", "primary_cost", "comparison",
    // "comparison_planned", "comparison_cost", "relaxed_tolerance", "fraction",
    // "plans_ok", "plans_failed"}
    void publish_plan_report(bool ok, const std::string & error)
    {
        ok ? ++plans_ok_ : ++plans_failed_;
        const double total_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - report_.start).count();
        auto num = [](double v) {
            if (!std::isfinite(v)) {return std::string("null");}
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%.4f", v);
            return std::string(buf);
            };
        auto quote = [](const std::string & text) {
            std::string out = "\"";
            for (const char c : text) {
                if (c == '"' || c == '\\') {out += '\\';}
                if (c == '\n') {out += "\\n"; continue;}
                out += c;
            }
            return out + "\"";
            };
        std_msgs::msg::String msg;
        msg.data = "{\"goal\": " + quote(report_goal_) +
            ", \"stage\": " + quote(report_stage_) +
            ", \"kind\": " + quote(report_.kind) +
            ", \"ok\": " + (ok ? "true" : "false") +
            ", \"error\": " + quote(error) +
            ", \"plan_s\": " + num(report_.plan_s >= 0.0 ? report_.plan_s : total_s) +
            ", \"total_s\": " + num(total_s) +
            ", \"ik_solutions\": " + std::to_string(report_.ik_solutions) +
            ", \"chosen\": " + std::to_string(report_.chosen) +
            ", \"primary\": " + std::to_string(report_.primary) +
            ", \"primary_cost\": " + num(report_.primary_cost) +
            ", \"comparison\": " + std::to_string(report_.comparison) +
            ", \"comparison_planned\": " + (report_.comparison_planned ? "true" : "false") +
            ", \"comparison_cost\": " + num(report_.comparison_cost) +
            ", \"relaxed_tolerance\": " + (report_.relaxed_tolerance ? "true" : "false") +
            ", \"fraction\": " + num(report_.fraction >= 0.0 ? report_.fraction :
                std::numeric_limits<double>::quiet_NaN()) +
            ", \"plans_ok\": " + std::to_string(plans_ok_) +
            ", \"plans_failed\": " + std::to_string(plans_failed_) + "}";
        plan_status_publisher_->publish(msg);
    }

    bool plan_and_move_cartesian(
        const geometry_msgs::msg::Pose & waypoint,
        std::string & error,
        bool avoid_collisions)
    {
        std::lock_guard<std::mutex> motion_lock(move_group_mutex_);
        const std::uint64_t planning_generation = scene_generation_.load();
        move_group_->setPoseReferenceFrame("base");
        move_group_->setStartStateToCurrentState();

        const auto start_state = move_group_->getCurrentState(WAIT_TIME);
        if (!start_state) {
            error = "Current robot state unavailable for Cartesian motion";
            return false;
        }

        std::vector<geometry_msgs::msg::Pose> waypoints;
        waypoints.push_back(waypoint);
        moveit_msgs::msg::RobotTrajectory trajectory;

        const double fraction = move_group_->computeCartesianPath(
            waypoints, MAX_CARTESIAN_STEP, CARTESIAN_JUMP_THRESHOLD,
            trajectory, avoid_collisions);
        report_.fraction = fraction;

        if (fraction < 0.999) {
            error = "Cartesian path incomplete; fraction = " + std::to_string(fraction);
            if (avoid_collisions) {
                error += describe_cartesian_block(waypoint, fraction);
            } else {
                error += " (collision checking was disabled; the remaining segment is not "
                    "kinematically feasible or violates joint/jump limits)";
            }
            return false;
        }

        // This independent posture validation remains enabled even when MoveIt
        // collision checking is disabled for the retract segment.
        const double posture_cost = trajectory_cost(trajectory, *start_state);
        if (!std::isfinite(posture_cost)) {
            error = "Cartesian trajectory rejected by the elbow/wrist separation or arm-height constraint";
            return false;
        }

        if (cancel_requested_.load()) {
            error = "Cartesian motion cancelled before trajectory execution";
            return false;
        }
        if (!begin_motion_if_scene_unchanged(planning_generation, error)) {
            return false;
        }
        report_.plan_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - report_.start).count();
        AtomicFlagResetGuard motion_guard(executing_motion_);
        const bool executed = static_cast<bool>(move_group_->execute(trajectory));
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
            "Manipulator ready; using online collision-aware MoveIt planning");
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