#include "task_manager/task_manager.hpp"

#include <chrono>
#include <cmath>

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
  count_before_pick_(0), failed_picks_(0), tray_located_(false), sim_pick_count_(0)
{
  // Action client for the actuation node: sends Manipulate goals (move, pick,
  // place) to the "manipulate" action server and receives their results.
  actuation_client_ = rclcpp_action::create_client<Manipulate>(this, "manipulate");

  base_frame_ = declare_parameter("base_frame", std::string("base"));
  tray_frame_ = declare_parameter("tray_frame", std::string("tray"));

  // Fixed poses [x, y, z, qx, qy, qz, qw]: home, and one bin per fastener type
  declare_parameter("home_frame", std::string("base"));
  declare_parameter("home_pose", std::vector<double>{});
  for (const std::string type : FASTENER_TYPES) {
    declare_parameter("place_" + type + "_frame", std::string("base"));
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
  declare_parameter("magnet_strength", 100.0);  // % while picking, holding and placing

  // How long to wait for the cameras before giving up, in s
  declare_parameter("locate_timeout", 10.0);
  declare_parameter("detect_timeout", 5.0);

  // Overhead camera: takes a picture and returns the tray centre on request.
  // The result is published as the tray frame so RViz and other nodes see it
  locate_client_ = create_client<LocateTray>(
    declare_parameter("locate_tray_service", std::string("/locate_tray")));
  tray_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

  // Wrist camera detections; only the latest message is kept
  const auto topic = declare_parameter(
    "detections_topic", std::string("/fastener_localiser/detections"));
  detections_sub_ = create_subscription<Detections>(
    topic, 10, [this](Detections::SharedPtr msg) { latest_detections_ = msg; });

  // RViz only: fake both cameras so the whole loop can be tested without them
  use_sim_ = declare_parameter("use_sim", false);
  if (use_sim_) {
    startSimulation();
  }

  timer_ = create_wall_timer(1s, [this]() { tick(); });

  RCLCPP_INFO(get_logger(), "Task manager started in state %s", toString(ur5e_state_).c_str());
}

void TaskManager::tick()
{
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
  switch (runGoal(Manipulate::Goal::PURE_MOVE, *home, 0.0, "home", false)) {
    case GoalStatus::IN_PROGRESS: return State::IDLE;
    case GoalStatus::SUCCEEDED:   return State::LOCATING_TRAY;
    case GoalStatus::FAILED:      return State::ERROR;
  }
  return State::ERROR;
}

TaskManager::State TaskManager::handleLocatingTray()
{
  if (timedOut("locate_timeout")) {
    locate_client_->prune_pending_requests();
    tray_future_ = {};
    RCLCPP_ERROR(get_logger(), "Tray not found by the overhead camera (/locate_tray)");
    return State::ERROR;
  }

  // Ask for a picture once the service is up, then wait for the answer
  if (!tray_future_.valid()) {
    if (locate_client_->service_is_ready()) {
      tray_future_ = locate_client_->async_send_request(
        std::make_shared<LocateTray::Request>()).share();
    }
    return State::LOCATING_TRAY;
  }
  if (tray_future_.wait_for(0s) != std::future_status::ready) {
    return State::LOCATING_TRAY;
  }
  const auto response = tray_future_.get();
  tray_future_ = {};
  if (!response->success) {
    // e.g. a marker hidden or a blurred frame: try again with a new picture
    RCLCPP_WARN(get_logger(), "Tray not located, retrying: %s", response->message.c_str());
    return State::LOCATING_TRAY;
  }

  // The tray pose becomes the tray frame: base_frame -> tray_frame
  const auto & tray = response->tray_pose;
  tray_tf_.header.stamp = now();
  tray_tf_.header.frame_id = tray.header.frame_id;
  tray_tf_.child_frame_id = tray_frame_;
  tray_tf_.transform.translation.x = tray.pose.position.x;
  tray_tf_.transform.translation.y = tray.pose.position.y;
  tray_tf_.transform.translation.z = tray.pose.position.z;
  tray_tf_.transform.rotation = tray.pose.orientation;
  tray_located_ = true;
  tray_tf_broadcaster_->sendTransform(tray_tf_);
  RCLCPP_INFO(get_logger(), "Tray located: %s", response->message.c_str());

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
  switch (runGoal(Manipulate::Goal::PURE_MOVE, observe_pose_, 0.0, "observe", false)) {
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
  switch (runGoal(Manipulate::Goal::MOVE_PICK, target_.pose, retract_dist, "pick", true)) {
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
  // Magnet on: PURE_MOVE keeps it at magnet_strength, so the fastener is held
  switch (runGoal(Manipulate::Goal::PURE_MOVE, observe_pose_, 0.0, "return", true)) {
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
  switch (runGoal(Manipulate::Goal::MOVE_PLACE, *bin, retract_dist, "place", true)) {
    case GoalStatus::IN_PROGRESS: return State::PLACING;
    case GoalStatus::SUCCEEDED:   return State::MOVING_TO_TRAY;
    case GoalStatus::FAILED:      return State::ERROR;
  }
  return State::ERROR;
}

TaskManager::GoalStatus TaskManager::runGoal(
  uint8_t operation, const geometry_msgs::msg::PoseStamped & target,
  double retract_dist, const std::string & what, bool magnet_on)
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
  goal.strength_percent = magnet_on ?
    static_cast<float>(get_parameter("magnet_strength").as_double()) : 0.0F;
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
  pose.pose.orientation = toolDownAlongTray();
  return toBaseFrame(pose);
}

geometry_msgs::msg::Quaternion TaskManager::toolDownAlongTray() const
{
  // Tool-down in the tray frame turns the tool by the tray's yaw. If that is
  // more than 90 deg from the base frame's tool-down, face the tool the other
  // way along the tray instead (tool-down turned 180 deg about the tray's z),
  // which is the same tray direction but a smaller wrist turn
  const auto & q = tray_tf_.transform.rotation;
  const double tray_yaw = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  geometry_msgs::msg::Quaternion down = toolDown();
  if (std::abs(tray_yaw) > M_PI / 2.0) {
    down.x = 0.0;
    down.y = 1.0;
  }
  return down;
}

std::optional<geometry_msgs::msg::PoseStamped> TaskManager::toBaseFrame(
  geometry_msgs::msg::PoseStamped pose) const
{
  if (pose.header.frame_id == base_frame_) {
    return pose;
  }
  if (pose.header.frame_id != tray_frame_ || !tray_located_) {
    RCLCPP_ERROR(
      get_logger(), "Cannot transform %s to %s%s", pose.header.frame_id.c_str(),
      base_frame_.c_str(), tray_located_ ? "" : ": tray not located yet");
    return std::nullopt;
  }
  // The tray does not move during the task, so the pose found in
  // LOCATING_TRAY applies no matter when the image was taken
  geometry_msgs::msg::PoseStamped in_base;
  tf2::doTransform(pose, in_base, tray_tf_);
  return in_base;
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
  seen.pose.orientation = toolDownAlongTray();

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
  // Overhead camera: answers /locate_tray with sim_tray_pose, given as
  // [x, y, z, qx, qy, qz, qw] of the tray centre in base_frame
  const auto tray = declare_parameter("sim_tray_pose", std::vector<double>{});
  if (tray.size() != 7) {
    RCLCPP_ERROR(get_logger(), "Set sim_tray_pose to [x, y, z, qx, qy, qz, qw]");
    return;
  }
  sim_locate_server_ = create_service<LocateTray>(
    get_parameter("locate_tray_service").as_string(),
    [this, tray](
      const std::shared_ptr<LocateTray::Request>, std::shared_ptr<LocateTray::Response> response)
    {
      response->success = true;
      response->message = "[sim] tray at sim_tray_pose";
      response->tray_pose.header.stamp = now();
      response->tray_pose.header.frame_id = base_frame_;
      response->tray_pose.pose.position.x = tray[0];
      response->tray_pose.pose.position.y = tray[1];
      response->tray_pose.pose.position.z = tray[2];
      response->tray_pose.pose.orientation.x = tray[3];
      response->tray_pose.pose.orientation.y = tray[4];
      response->tray_pose.pose.orientation.z = tray[5];
      response->tray_pose.pose.orientation.w = tray[6];
    });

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
