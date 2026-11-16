#include "task_manager/task_manager.hpp"

#include <chrono>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;

namespace
{
const char * const FASTENER_TYPES[] = {"hex_screw", "hex_bolt", "washer"};

/// Quaternion that points the tool straight down in the frame it is used in.
geometry_msgs::msg::Quaternion toolDown()
{
  geometry_msgs::msg::Quaternion q;
  q.x = 1.0;
  q.w = 0.0;
  return q;
}
}  // namespace

TaskManager::TaskManager()
: Node("task_manager"), ur5e_state_(State::IDLE), state_entered_(now()), arrived_at_(now()),
  count_before_pick_(0), failed_picks_(0), sim_pick_count_(0)
{
  // Action client for the actuation node: sends Manipulate goals (move, pick,
  // place) to the "manipulate" action server and receives their results.
  actuation_client_ = rclcpp_action::create_client<Manipulate>(this, "manipulate");

  base_frame_ = declare_parameter("base_frame", std::string("base_link"));
  tray_frame_ = declare_parameter("tray_frame", std::string("tray"));

  // Fixed poses [x, y, z, qx, qy, qz, qw]: home, and one bin per fastener type
  declare_parameter("home_frame", std::string("base_link"));
  declare_parameter("home_pose", std::vector<double>{});
  for (const std::string type : FASTENER_TYPES) {
    declare_parameter("place_" + type + "_frame", std::string("base_link"));
    declare_parameter("place_" + type + "_pose", std::vector<double>{});
  }

  // Observation pose: [x, y] of the tray centre in the tray frame, and how high
  // above the tray the TCP goes so the wrist camera sees all 4 corner markers
  declare_parameter("tray_centre", std::vector<double>{0.0, 0.0});
  declare_parameter("observe_height", 0.35);

  // Picking and placing
  declare_parameter("pick_z_offset", 0.0);   // above the tray surface, in m
  declare_parameter("pick_retract_dist", 0.05);
  declare_parameter("place_retract_dist", 0.05);
  declare_parameter("max_pick_attempts", 3);   // failed picks in a row before giving up

  // How long to wait for the cameras before giving up, in s
  declare_parameter("locate_timeout", 10.0);
  declare_parameter("detect_timeout", 5.0);

  // Tray transform from the overhead camera. The listener fills the buffer from
  // its own background thread (standard for TF); the state machine itself
  // still runs on one thread and only reads the buffer
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Wrist camera detections; only the latest message is kept
  const auto topic = declare_parameter(
    "detections_topic", std::string("/fastener_localiser/detections"));
  detections_sub_ = create_subscription<Detections>(
    topic, 10, [this](Detections::SharedPtr msg) { latest_detections_ = msg; });

  // Workspace guard (webcam 2 watching the global ArUco marker area). The
  // manipulator stops the arm itself; here the state machine just pauses so
  // the aborted goal is retried instead of ending the task in ERROR
  const auto guard_topic = declare_parameter(
    "workspace_guard_topic", std::string("/workspace_guard/stop"));
  declare_parameter("workspace_guard_timeout", 0.5);
  guard_last_msg_ = now();
  guard_sub_ = create_subscription<std_msgs::msg::Bool>(
    guard_topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::Bool::SharedPtr msg) {
      guard_seen_ = true;
      guard_stop_ = msg->data;
      guard_last_msg_ = now();
    });

  // RViz only: fake both cameras so the whole loop can be tested without them
  use_sim_ = declare_parameter("use_sim", false);
  if (use_sim_) {
    startSimulation();
  }

  timer_ = create_wall_timer(1s, [this]() { tick(); });

  RCLCPP_INFO(get_logger(), "Task manager started in state %s", toString(ur5e_state_).c_str());
}

bool TaskManager::guardStopActive() const
{
  if (!guard_seen_) {
    return false;   // no guard running; the manipulator decides if that is OK
  }
  const double timeout = get_parameter("workspace_guard_timeout").as_double();
  if (timeout > 0.0 && (now() - guard_last_msg_).seconds() > timeout) {
    return true;
  }
  return guard_stop_;
}

void TaskManager::tick()
{
  if (ur5e_state_ == State::DONE || ur5e_state_ == State::ERROR) {
    return;
  }

  if (guardStopActive()) {
    if (!paused_) {
      paused_ = true;
      RCLCPP_WARN(
        get_logger(), "PAUSED in %s: workspace guard reports a person in the work area",
        toString(ur5e_state_).c_str());
    }
    // A goal in flight is aborted by the manipulator with "SAFETY STOP";
    // runGoal() reads that after resuming and sends the goal again
    return;
  }
  if (paused_) {
    paused_ = false;
    // Restart the state's timeouts, and only trust camera images taken
    // after the person has left
    state_entered_ = now();
    arrived_at_ = now();
    RCLCPP_WARN(get_logger(), "RESUMING %s: work area clear", toString(ur5e_state_).c_str());
  }

  State next = ur5e_state_;

  switch (ur5e_state_) {
    case State::IDLE:
      next = handleIdle();
      break;
    case State::LOCATING_TRAY:
      next = handleLocatingTray();
      break;
    case State::MOVING_TO_TRAY:
      next = handleMovingToTray();
      break;
    case State::DETECTING:
      next = handleDetecting();
      break;
    case State::PICKING:
      next = handlePicking();
      break;
    case State::RETURNING:
      next = handleReturning();
      break;
    case State::VERIFYING:
      next = handleVerifying();
      break;
    case State::PLACING:
      next = handlePlacing();
      break;
    case State::DONE:
    case State::ERROR:
      // Terminal states: nothing more to do
      return;
  }

  if (next != ur5e_state_) {
    transitionTo(next);
  }
}

void TaskManager::transitionTo(State next)
{
  RCLCPP_INFO(
    get_logger(), "%s -> %s", toString(ur5e_state_).c_str(), toString(next).c_str());
  ur5e_state_ = next;
  state_entered_ = now();
}

TaskManager::State TaskManager::handleIdle()
{
  const auto home = poseFromParams("home");
  if (!home) {
    return State::ERROR;
  }
  switch (runGoal(Manipulate::Goal::PURE_MOVE, *home, 0.0, "home")) {
    case GoalStatus::IN_PROGRESS: return State::IDLE;
    case GoalStatus::SUCCEEDED:   return State::LOCATING_TRAY;
    case GoalStatus::FAILED:      return State::ERROR;
  }
  return State::ERROR;
}

TaskManager::State TaskManager::handleLocatingTray()
{
  // The overhead camera publishes base_frame -> tray_frame once it sees the
  // tray's corner markers
  if (!tf_buffer_->canTransform(base_frame_, tray_frame_, tf2::TimePointZero)) {
    if (timedOut("locate_timeout")) {
      RCLCPP_ERROR(
        get_logger(), "Tray not found: no %s -> %s transform from the overhead camera",
        base_frame_.c_str(), tray_frame_.c_str());
      return State::ERROR;
    }
    return State::LOCATING_TRAY;
  }

  const auto centre = get_parameter("tray_centre").as_double_array();
  if (centre.size() != 2) {
    RCLCPP_ERROR(get_logger(), "Set tray_centre to [x, y] in the tray frame");
    return State::ERROR;
  }
  const auto observe = trayPoseInBase(
    centre[0], centre[1], get_parameter("observe_height").as_double());
  if (!observe) {
    return State::ERROR;
  }
  observe_pose_ = *observe;
  RCLCPP_INFO(
    get_logger(), "Tray found, observing from (%.3f, %.3f, %.3f)",
    observe_pose_.pose.position.x, observe_pose_.pose.position.y,
    observe_pose_.pose.position.z);
  return State::MOVING_TO_TRAY;
}

TaskManager::State TaskManager::handleMovingToTray()
{
  switch (runGoal(Manipulate::Goal::PURE_MOVE, observe_pose_, 0.0, "observe")) {
    case GoalStatus::IN_PROGRESS:
      return State::MOVING_TO_TRAY;
    case GoalStatus::SUCCEEDED:
      arrived_at_ = now();
      return State::DETECTING;
    case GoalStatus::FAILED:
      return State::ERROR;
  }
  return State::ERROR;
}

TaskManager::State TaskManager::handleDetecting()
{
  // Only trust a picture taken after the arm stopped, not one from mid-move
  if (!haveFreshDetections()) {
    if (timedOut("detect_timeout")) {
      RCLCPP_ERROR(get_logger(), "No detections from the wrist camera");
      return State::ERROR;
    }
    return State::DETECTING;
  }

  count_before_pick_ = static_cast<int>(latest_detections_->detections.size());
  RCLCPP_INFO(get_logger(), "%d fasteners on tray", count_before_pick_);
  if (count_before_pick_ == 0) {
    return State::DONE;
  }
  if (!chooseTarget(*latest_detections_)) {
    return State::ERROR;
  }
  RCLCPP_INFO(
    get_logger(), "Picking %s at (%.3f, %.3f, %.3f)", target_.label.c_str(),
    target_.pose.pose.position.x, target_.pose.pose.position.y, target_.pose.pose.position.z);
  return State::PICKING;
}

TaskManager::State TaskManager::handlePicking()
{
  const double retract_dist = get_parameter("pick_retract_dist").as_double();
  switch (runGoal(Manipulate::Goal::MOVE_PICK, target_.pose, retract_dist, "pick")) {
    case GoalStatus::IN_PROGRESS:
      return State::PICKING;
    case GoalStatus::SUCCEEDED:
      // The arm finished the pick motion, but that does not mean it is
      // holding the fastener; VERIFYING checks that
      if (use_sim_) {
        simulatePick();
      }
      return State::RETURNING;
    case GoalStatus::FAILED:
      return State::ERROR;
  }
  return State::ERROR;
}

TaskManager::State TaskManager::handleReturning()
{
  // TODO: PURE_MOVE turns the magnet off before moving, which would drop the
  // fastener on the real robot. Needs an actuation operation that moves
  // without changing the magnet before testing on hardware.
  switch (runGoal(Manipulate::Goal::PURE_MOVE, observe_pose_, 0.0, "return")) {
    case GoalStatus::IN_PROGRESS:
      return State::RETURNING;
    case GoalStatus::SUCCEEDED:
      arrived_at_ = now();
      return State::VERIFYING;
    case GoalStatus::FAILED:
      return State::ERROR;
  }
  return State::ERROR;
}

TaskManager::State TaskManager::handleVerifying()
{
  if (!haveFreshDetections()) {
    if (timedOut("detect_timeout")) {
      RCLCPP_ERROR(get_logger(), "No detections from the wrist camera");
      return State::ERROR;
    }
    return State::VERIFYING;
  }

  const int count_now = static_cast<int>(latest_detections_->detections.size());
  if (count_now < count_before_pick_) {
    RCLCPP_INFO(get_logger(), "Pick verified, %d fasteners left on tray", count_now);
    failed_picks_ = 0;
    return State::PLACING;
  }

  ++failed_picks_;
  const int max_attempts = static_cast<int>(get_parameter("max_pick_attempts").as_int());
  if (failed_picks_ >= max_attempts) {
    RCLCPP_ERROR(get_logger(), "Fastener dropped %d times, giving up", failed_picks_);
    return State::ERROR;
  }
  // Choose again rather than retrying the same spot: the fastener may have moved
  RCLCPP_WARN(
    get_logger(), "Fastener still on tray, retrying pick (%d/%d failed)",
    failed_picks_, max_attempts);
  return State::DETECTING;
}

TaskManager::State TaskManager::handlePlacing()
{
  const auto bin = poseFromParams("place_" + target_.label);
  if (!bin) {
    return State::ERROR;
  }
  const double retract_dist = get_parameter("place_retract_dist").as_double();
  switch (runGoal(Manipulate::Goal::MOVE_PLACE, *bin, retract_dist, "place")) {
    case GoalStatus::IN_PROGRESS: return State::PLACING;
    case GoalStatus::SUCCEEDED:   return State::MOVING_TO_TRAY;
    case GoalStatus::FAILED:      return State::ERROR;
  }
  return State::ERROR;
}

TaskManager::GoalStatus TaskManager::runGoal(
  uint8_t operation, const geometry_msgs::msg::PoseStamped & target,
  double retract_dist, const std::string & what)
{
  if (result_future_.valid()) {
    if (result_future_.wait_for(0s) != std::future_status::ready) {
      return GoalStatus::IN_PROGRESS;
    }
    const auto result = result_future_.get();
    result_future_ = {};
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED ||
      !result.result || !result.result->success)
    {
      // Stopped by the workspace guard: not a failure. Pause, and the
      // state sends the same goal again once the area is clear
      if (result.result &&
        result.result->message.find("SAFETY STOP") != std::string::npos)
      {
        RCLCPP_WARN(
          get_logger(), "%s interrupted by the workspace guard; will retry: %s",
          what.c_str(), result.result->message.c_str());
        paused_ = true;
        return GoalStatus::IN_PROGRESS;
      }
      RCLCPP_ERROR(
        get_logger(), "%s request failed: %s", what.c_str(),
        result.result ? result.result->message.c_str() : "no result");
      return GoalStatus::FAILED;
    }
    return GoalStatus::SUCCEEDED;
  }

  if (goal_future_.valid()) {
    if (goal_future_.wait_for(0s) != std::future_status::ready) {
      return GoalStatus::IN_PROGRESS;
    }
    const auto goal_handle = goal_future_.get();
    goal_future_ = {};
    if (!goal_handle) {
      RCLCPP_ERROR(get_logger(), "%s request rejected by actuation", what.c_str());
      return GoalStatus::FAILED;
    }
    result_future_ = actuation_client_->async_get_result(goal_handle);
    return GoalStatus::IN_PROGRESS;
  }

  if (!actuation_client_->action_server_is_ready()) {
    return GoalStatus::IN_PROGRESS;
  }

  Manipulate::Goal goal;
  goal.operation = operation;
  goal.retract_dist = retract_dist;
  goal.target_pose = target;
  goal.target_pose.header.stamp = now();
  goal_future_ = actuation_client_->async_send_goal(goal);
  return GoalStatus::IN_PROGRESS;
}

std::optional<geometry_msgs::msg::PoseStamped> TaskManager::poseFromParams(
  const std::string & name) const
{
  if (!has_parameter(name + "_pose") || !has_parameter(name + "_frame")) {
    RCLCPP_ERROR(get_logger(), "No %s_pose parameter", name.c_str());
    return std::nullopt;
  }
  const auto values = get_parameter(name + "_pose").as_double_array();
  if (values.size() != 7) {
    RCLCPP_ERROR(get_logger(), "Set %s_pose to [x, y, z, qx, qy, qz, qw]", name.c_str());
    return std::nullopt;
  }

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = get_parameter(name + "_frame").as_string();
  pose.pose.position.x = values[0];
  pose.pose.position.y = values[1];
  pose.pose.position.z = values[2];
  pose.pose.orientation.x = values[3];
  pose.pose.orientation.y = values[4];
  pose.pose.orientation.z = values[5];
  pose.pose.orientation.w = values[6];
  return pose;
}

std::optional<geometry_msgs::msg::PoseStamped> TaskManager::trayPoseInBase(
  double x, double y, double z) const
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = tray_frame_;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = z;
  pose.pose.orientation = toolDown();
  return toBaseFrame(pose);
}

std::optional<geometry_msgs::msg::PoseStamped> TaskManager::toBaseFrame(
  geometry_msgs::msg::PoseStamped pose) const
{
  // A zero stamp asks TF for the latest transform: the tray does not move
  // during the task, so it does not matter when the image was taken
  pose.header.stamp = builtin_interfaces::msg::Time();
  try {
    return tf_buffer_->transform(pose, base_frame_);
  } catch (const tf2::TransformException & e) {
    RCLCPP_ERROR(
      get_logger(), "Cannot transform %s to %s: %s",
      pose.header.frame_id.c_str(), base_frame_.c_str(), e.what());
    return std::nullopt;
  }
}

bool TaskManager::chooseTarget(const Detections & detections)
{
  const vision_msgs::msg::Detection3D * best = nullptr;
  for (const auto & detection : detections.detections) {
    if (detection.results.empty()) {
      continue;
    }
    if (!best || detection.results[0].hypothesis.score > best->results[0].hypothesis.score) {
      best = &detection;
    }
  }
  if (!best) {
    RCLCPP_ERROR(get_logger(), "No usable detections to pick from");
    return false;
  }

  // The cameras only measure where the fastener is on the tray; the pick
  // height and tool-down orientation are set here, in the detection's frame
  geometry_msgs::msg::PoseStamped seen;
  seen.header = detections.header;
  seen.pose.position = best->results[0].pose.pose.position;
  seen.pose.position.z = get_parameter("pick_z_offset").as_double();
  seen.pose.orientation = toolDown();

  const auto pick_pose = toBaseFrame(seen);
  if (!pick_pose) {
    return false;
  }
  target_ = {best->results[0].hypothesis.class_id, *pick_pose};
  return true;
}

bool TaskManager::haveFreshDetections() const
{
  return latest_detections_ && rclcpp::Time(latest_detections_->header.stamp) >= arrived_at_;
}

bool TaskManager::timedOut(const std::string & timeout_param) const
{
  return (now() - state_entered_).seconds() > get_parameter(timeout_param).as_double();
}

void TaskManager::startSimulation()
{
  // Overhead camera: where the tray is, as [x, y, z, qx, qy, qz, qw] of the
  // tray frame in base_frame
  const auto tray = declare_parameter("sim_tray_pose", std::vector<double>{});
  if (tray.size() != 7) {
    RCLCPP_ERROR(get_logger(), "Set sim_tray_pose to [x, y, z, qx, qy, qz, qw]");
    return;
  }
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = now();
  tf.header.frame_id = base_frame_;
  tf.child_frame_id = tray_frame_;
  tf.transform.translation.x = tray[0];
  tf.transform.translation.y = tray[1];
  tf.transform.translation.z = tray[2];
  tf.transform.rotation.x = tray[3];
  tf.transform.rotation.y = tray[4];
  tf.transform.rotation.z = tray[5];
  tf.transform.rotation.w = tray[6];
  sim_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
  sim_tf_broadcaster_->sendTransform(tf);

  // Wrist camera: fasteners in a row through the tray centre, 4 cm apart,
  // cycling through the types
  const int count = static_cast<int>(declare_parameter("sim_num_fasteners", 3));
  declare_parameter("sim_drop_every_n_picks", 0);   // 0 = never
  const auto centre = get_parameter("tray_centre").as_double_array();
  for (int i = 0; i < count; ++i) {
    const double x = centre.at(0) + 0.04 * (i - (count - 1) / 2.0);
    sim_fasteners_.push_back({FASTENER_TYPES[i % 3], x, centre.at(1)});
  }

  sim_detections_pub_ = create_publisher<Detections>(
    get_parameter("detections_topic").as_string(), 10);
  sim_timer_ = create_wall_timer(200ms, [this]() { publishSimDetections(); });

  RCLCPP_WARN(get_logger(), "[sim] Simulating the cameras with %d fasteners", count);
}

void TaskManager::publishSimDetections()
{
  Detections msg;
  msg.header.stamp = now();
  msg.header.frame_id = tray_frame_;
  for (const auto & fastener : sim_fasteners_) {
    vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
    hypothesis.hypothesis.class_id = fastener.label;
    hypothesis.hypothesis.score = 0.9;
    hypothesis.pose.pose.position.x = fastener.x;
    hypothesis.pose.pose.position.y = fastener.y;
    hypothesis.pose.pose.orientation.w = 1.0;

    vision_msgs::msg::Detection3D detection;
    detection.header = msg.header;
    detection.id = fastener.label;
    detection.bbox.center = hypothesis.pose.pose;
    detection.results.push_back(hypothesis);
    msg.detections.push_back(detection);
  }
  sim_detections_pub_->publish(msg);
}

void TaskManager::simulatePick()
{
  ++sim_pick_count_;
  const int drop_every = static_cast<int>(get_parameter("sim_drop_every_n_picks").as_int());
  if (drop_every > 0 && sim_pick_count_ % drop_every == 0) {
    RCLCPP_WARN(get_logger(), "[sim] Simulating a dropped fastener");
    return;
  }
  for (auto it = sim_fasteners_.begin(); it != sim_fasteners_.end(); ++it) {
    if (it->label == target_.label) {
      sim_fasteners_.erase(it);
      return;
    }
  }
}

std::string TaskManager::toString(State state)
{
  switch (state) {
    case State::IDLE:
      return "IDLE";
    case State::LOCATING_TRAY:
      return "LOCATING_TRAY";
    case State::MOVING_TO_TRAY:
      return "MOVING_TO_TRAY";
    case State::DETECTING:
      return "DETECTING";
    case State::PICKING:
      return "PICKING";
    case State::RETURNING:
      return "RETURNING";
    case State::VERIFYING:
      return "VERIFYING";
    case State::PLACING:
      return "PLACING";
    case State::DONE:
      return "DONE";
    case State::ERROR:
      return "ERROR";
  }
  return "UNKNOWN";
}
