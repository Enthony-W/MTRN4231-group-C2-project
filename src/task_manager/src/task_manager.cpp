#include "task_manager/task_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <regex>

#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Transform.h"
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
  // The observe pose puts the CAMERA (not the magnet) over the tray centre.
  // camera_frame's offset from the magnet face comes from TF (the URDF's
  // wrist_camera_joint); camera_offset_xy [x, y] in the tool frame (m) is used
  // if that TF is not available
  declare_parameter("camera_frame", std::string("wrist_camera_optical"));
  declare_parameter("tcp_frame", std::string("magnet_tip"));
  declare_parameter("camera_offset_xy", std::vector<double>{0.0, -0.100});
  // true: at the observe pose the camera picture is square to the tray, with
  // the tray's long edge across the picture. false: the camera points straight
  // away from the robot base, whatever the tray's angle
  declare_parameter("observe_square_to_tray", true);

  // Picking and placing
  declare_parameter("pick_z_offset", 0.0);   // above the tray surface, in m
  // Per type, as a change to pick_z_offset (m, + = higher): a washer is
  // thinner than a hex bolt / nut, so the magnet goes 8 mm lower for it.
  // pick_z_<type> >= 0 instead sets that type's height outright
  for (const std::string type : FASTENER_TYPES) {
    declare_parameter("pick_z_change_" + type, type == std::string("washer") ? -0.008 : 0.0);
    declare_parameter("pick_z_" + type, -1.0);
  }
  // Screws: turn the wrist so the wrist (depth) camera's long side lies along
  // the screw, from the screw direction in the detection's orientation (x
  // axis along the screw). The camera's long side is taken as its picture x
  // axis (a RealSense's stereo bar runs along the picture's width), read
  // from TF tcp_frame -> camera_frame; camera_long_axis_offset_deg is added
  // on top (e.g. 90 if the camera is mounted with its long side along the
  // picture's y). Other parts keep the plain tool-down pick
  declare_parameter("align_screw_with_camera", true);
  declare_parameter("camera_long_axis_offset_deg", 0.0);
  declare_parameter("pick_retract_dist", 0.05);
  declare_parameter("place_retract_dist", 0.05);
  declare_parameter("max_pick_attempts", 3);   // failed picks in a row before giving up
  declare_parameter("magnet_strength", 100.0);  // % while picking, holding and placing
  // Per type: overrides magnet_strength (too strong lifts several small parts,
  // too weak drops big ones). -1 = use magnet_strength
  for (const std::string type : FASTENER_TYPES) {
    declare_parameter("magnet_strength_" + type, -1.0);
  }
  // Placing into a tagged bin uses the <bin><suffix> frame (scene_visualiser:
  // bin_N_place = the angled approach through each bin's front slot)
  declare_parameter("bin_place_suffix", std::string("_place"));
  declare_parameter("max_goal_retries", 2);    // re-sends of a failed goal (e.g. planning)
  // A part whose pick can't be planned is skipped; detections this close to
  // it (m, in base) count as the same part
  declare_parameter("skip_radius", 0.02);

  // How long to wait for the cameras before giving up, in s. detect_timeout
  // starts once settle_time is over
  declare_parameter("locate_timeout", 10.0);
  declare_parameter("detect_timeout", 5.0);

  // s to wait after the arm stops above the tray before a wrist camera
  // picture counts, so the camera has stopped shaking (DETECTING, VERIFYING)
  declare_parameter("settle_time", 2.0);

  // Overhead camera: takes a picture and returns the tray centre on request.
  // The result is published as the tray frame so RViz and other nodes see it
  locate_client_ = create_client<LocateTray>(
    declare_parameter("locate_tray_service", std::string("/locate_tray")));
  tray_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);


  // Wrist camera detections; only the latest message is kept
  const auto topic = declare_parameter(
    "detections_topic", std::string("/fastener_detector/pieces"));
  detections_sub_ = create_subscription<Detections>(
    topic, 10, [this](Detections::SharedPtr msg) {
      latest_detections_ = msg;
      if (next_pick_pub_) {publishNextPick();}
    });

  // Bin frames (bin_0 ... from scene_visualiser) and what each bin holds
  // (cell_layout.yaml until the bins' ArUco markers are read, then the bin
  // carrying each type's marker)
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  bin_labels_sub_ = create_subscription<std_msgs::msg::String>(
    "/cell/bin_labels", rclcpp::QoS(1).transient_local(),
    [this](std_msgs::msg::String::SharedPtr msg) { onBinLabels(msg); });

  // Bin scan (every Start, after the overhead camera has located the tray and
  // rack): the wrist camera looks at all 9 bins' ArUco markers at once.
  // The CAMERA is put bin_scan_distance from bin_scan_target (in
  // bin_scan_frame: the middle bin's marker), looking at it from in front of
  // the rack, bin_scan_tilt_deg down from horizontal. bin_scan_distance <= 0:
  // the same camera distance as at the tray observe pose (observe_height +
  // the camera's height above the magnet face, from TF)
  declare_parameter("scan_bins", true);   // false = keep the cell_layout.yaml bins
  // after the workspace guard stopped a sort: locate the tray + rack and read
  // the bin markers again before the next pick (a person may have moved them)
  declare_parameter("rescan_after_guard", true);
  declare_parameter("bin_scan_frame", std::string("bin_rack"));
  declare_parameter("bin_scan_target", std::vector<double>{0.0, 0.0965, 0.2631});
  declare_parameter("bin_scan_tilt_deg", 45.0);
  declare_parameter("bin_scan_distance", -1.0);
  declare_parameter("bin_scan_timeout", 10.0);   // s for the scan service to answer
  scan_client_ = create_client<std_srvs::srv::Trigger>(
    declare_parameter("bin_scan_service", std::string("/bin_tags/scan")));
  magnet_client_ = create_client<custom_interfaces::srv::SetMagnet>("/set_magnet");
  // Marker id each type follows (control panel -> scene_visualiser)
  marker_types_sub_ = create_subscription<std_msgs::msg::String>(
    "/cell/bin_marker_types", rclcpp::QoS(1).transient_local(),
    [this](std_msgs::msg::String::SharedPtr msg) {
      static const std::regex entry("\"(\\w+)\"\\s*:\\s*(-?\\d+)");
      std::map<std::string, int> ids;
      for (std::sregex_iterator it(msg->data.begin(), msg->data.end(), entry), end;
        it != end; ++it)
      {
        ids[(*it)[1].str()] = std::stoi((*it)[2].str());
      }
      marker_of_ = ids;
    });
  // Workspace guard (webcam 2 watching the global ArUco marker area). The
  // manipulator stops the arm itself; here the state machine just pauses so
  // the aborted goal is retried instead of ending the task in ERROR
  const auto guard_topic = declare_parameter(
    "workspace_guard_topic", std::string("/workspace_guard/stop"));
  declare_parameter("workspace_guard_timeout", 0.5);
  guard_last_msg_ = now();
  // On/off switch (control panel -> manipulator, which latches the state here)
  guard_active_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/workspace_guard/active", rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::Bool::SharedPtr msg) {guard_active_ = msg->data;});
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

  // Operator control: RViz control panel. auto_start false = wait in READY
  // for "start" (or a test); true = sort straight away (tests, old scripts)
  if (!declare_parameter("auto_start", true)) {
    ur5e_state_ = State::READY;
  } else {
    scan_pending_ = true;   // starting straight away = a Start
  }
  for (const std::string type : FASTENER_TYPES) {sorted_[type] = 0;}
  state_pub_ = create_publisher<std_msgs::msg::String>(
    "/task_manager/state", rclcpp::QoS(1).transient_local());
  sorted_pub_ = create_publisher<std_msgs::msg::String>(
    "/task_manager/sorted", rclcpp::QoS(1).transient_local());
  event_pub_ = create_publisher<std_msgs::msg::String>("/task_manager/events", 50);
  tray_count_pub_ = create_publisher<std_msgs::msg::String>(
    "/task_manager/tray_count", rclcpp::QoS(1).transient_local());
  tray_pieces_pub_ = create_publisher<Detections>(
    "/task_manager/tray_pieces", rclcpp::QoS(1).transient_local());
  held_pub_ = create_publisher<std_msgs::msg::String>(
    "/task_manager/held", rclcpp::QoS(1).transient_local());
  target_pub_ = create_publisher<std_msgs::msg::String>(
    "/task_manager/target", rclcpp::QoS(1).transient_local());
  next_pick_pub_ = create_publisher<std_msgs::msg::String>(
    "/task_manager/next_pick", rclcpp::QoS(1).transient_local());
  command_srv_ = create_service<TaskCommand>(
    "/task_manager/command",
    [this](const std::shared_ptr<TaskCommand::Request> req,
    std::shared_ptr<TaskCommand::Response> res) {onCommand(req, res);});
  // Tray model for RViz and the manipulator's collision scene
  // (scene_visualiser / manipulator read /tray_pose = the unsorted_tray.obj
  // frame). The mesh is 340 mm long along its y axis, the tray frame's x is
  // along the tray, so the mesh is turned by tray_mesh_yaw about z
  tray_mesh_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/tray_pose", 10);
  declare_parameter("tray_mesh_yaw", 1.5707963);

  // Live tray from the overhead camera (tray_localiser, every live_period s)
  declare_parameter("live_tray_min_move", 0.005);     // m
  declare_parameter("live_tray_min_turn_deg", 1.0);
  live_tray_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    declare_parameter("live_tray_topic", std::string("/tray_localiser/tray_pose")), 10,
    [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) { onLiveTray(msg); });
  status_timer_ = create_wall_timer(1s, [this]() {
        publishStatus();
        if (tray_located_) {publishTrayMesh();}   // late subscribers; unchanged = ignored
      });
  publishSorted();

  // Each state change waits for the next tick, so a slow tick adds directly
  // to the cycle time
  const double tick_period = declare_parameter("tick_period", 0.1);
  timer_ = create_wall_timer(
    std::chrono::duration<double>(tick_period), [this]() { tick(); });

  RCLCPP_INFO(get_logger(), "Task manager started in state %s", toString(ur5e_state_).c_str());
}

bool TaskManager::guardStopActive() const
{
  if (!guard_active_) {
    return false;   // switched off in the control panel
  }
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
      event("paused");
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
    event("resumed");
    const bool sorting = ur5e_state_ != State::READY && ur5e_state_ != State::TESTING;
    if (sorting && get_parameter("rescan_after_guard").as_bool()) {
      rescan_after_guard_ = true;
      RCLCPP_WARN(
        get_logger(), "Workspace guard stopped the sort: the tray, rack and bins are located "
        "again before the next pick");
    }
    // Over the tray waiting for a picture (nothing on the magnet, no move in
    // flight): go and locate everything again now. Other states get there at
    // their next move back to the tray (transitionTo)
    // On the way to a bin with a part (PLACING, no move in flight): take the
    // part home and locate everything again first, magnet on throughout.
    // (A move still in flight: runGoal reads its SAFETY STOP first, which
    // pauses once more, and this runs at the next resume.)
    const bool goal_in_flight = goal_future_.valid() || result_future_.valid();
    if (rescan_after_guard_ && !goal_in_flight &&
      (ur5e_state_ == State::DETECTING || ur5e_state_ == State::PLACING))
    {
      transitionTo(ur5e_state_);
      return;
    }
    // Restart the state's timeouts, and only trust camera images taken
    // after the person has left
    state_entered_ = now();
    arrived_at_ = now();
    RCLCPP_WARN(get_logger(), "RESUMING %s: work area clear", toString(ur5e_state_).c_str());
  }

  State next = ur5e_state_;

  if (recovering_ && ur5e_state_ != State::DONE && ur5e_state_ != State::ERROR) {
    // Keep holding the part if there is one (PLACING)
    const auto home = poseFromParams("home");
    const int retries = goal_retries_;
    const auto status = home ?
      runGoal(Manipulate::Goal::PURE_MOVE, *home, 0.0, "recovery move (home)",
              ur5e_state_ == State::PLACING || rescan_holding_) :
      GoalStatus::FAILED;
    if (status == GoalStatus::IN_PROGRESS) {
      return;
    }
    goal_retries_ = retries;   // runGoal resets it on success
    recovering_ = false;
  }

  switch (ur5e_state_) {
    case State::IDLE:
      next = handleIdle();
      break;
    case State::SCANNING_BINS:
      next = handleScanningBins();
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
    case State::TESTING:
      next = handleTesting();
      break;
    case State::READY:
    case State::DONE:
    case State::ERROR:
      // Waiting for the operator: nothing to do
      return;
  }

  if (next != ur5e_state_) {
    transitionTo(next);
  }
}

void TaskManager::transitionTo(State next)
{
  // Stop button / single-step tests: only stop where nothing is held
  const bool safe_stop = !rescan_holding_ && (next == State::IDLE || next == State::SCANNING_BINS ||
    next == State::LOCATING_TRAY || next == State::MOVING_TO_TRAY || next == State::DETECTING);
  if (stop_requested_ && safe_stop) {
    RCLCPP_INFO(get_logger(), "Stopped by the operator");
    stop_requested_ = false;
    next = State::READY;
  } else if (stop_at_ && next == *stop_at_) {
    stop_at_.reset();
    next = State::READY;
  }
  // After a workspace guard stop: at the first point with nothing on the
  // magnet (going back over the tray), go home, locate the tray + rack and
  // read the bin markers again first (IDLE -> LOCATING_TRAY -> SCANNING_BINS)
  // With a part on the magnet (about to place it) the same, holding it:
  // IDLE -> LOCATING_TRAY -> SCANNING_BINS -> PLACING, magnet on throughout
  if (rescan_after_guard_ && !stop_at_ &&
    (next == State::MOVING_TO_TRAY || next == State::DETECTING || next == State::PLACING))
  {
    rescan_after_guard_ = false;
    rescan_holding_ = next == State::PLACING;
    scan_pending_ = get_parameter("scan_bins").as_bool();
    tray_located_ = false;
    RCLCPP_WARN(
      get_logger(), "After the workspace guard stop: going home%s to locate the tray and rack%s",
      rescan_holding_ ? (" holding the " + target_.label).c_str() : "",
      scan_pending_ ? " and read the bin markers again" : "");
    event(std::string("rescan after guard") + (rescan_holding_ ? " holding " + target_.label : ""));
    next = State::IDLE;
  } else if (rescan_holding_ && next == State::PLACING) {
    rescan_holding_ = false;     // rescanned: place the part as usual
  }
  if (next == State::READY || next == State::DONE || next == State::ERROR) {
    rescan_after_guard_ = false;
    rescan_holding_ = false;
    one_cycle_ = false;
    stop_requested_ = false;
    stop_at_.reset();
    recovering_ = false;
    // a bin scan cut short (abort, stop, error) starts from the move next time
    scan_moved_ = false;
    scan_pose_.reset();
    scan_future_ = {};
    scan_pending_ = false;
    put_back_ = false;
  }
  RCLCPP_INFO(
    get_logger(), "%s -> %s", toString(ur5e_state_).c_str(), toString(next).c_str());
  if (next != ur5e_state_) {
    if (next == State::DONE) {event("done");}
    if (next == State::ERROR) {event("error");}
    if (next == State::READY) {event("ready");}
    if (next == State::TESTING) {event("test " + test_name_);}
  }
  ur5e_state_ = next;
  state_entered_ = now();
  goal_retries_ = 0;
  publishStatus();
}

TaskManager::State TaskManager::retryOrError(State current, const std::string & what)
{
  const int max_retries = static_cast<int>(get_parameter("max_goal_retries").as_int());
  if (goal_retries_ < max_retries) {
    ++goal_retries_;
    RCLCPP_WARN(
      get_logger(), "Retrying %s (%d/%d), via home", what.c_str(), goal_retries_, max_retries);
    event("retry " + what);
    recovering_ = true;
    return current;
  }
  event("goal_failed " + what);
  return State::ERROR;
}

double TaskManager::pickZFor(const std::string & label) const
{
  const std::string name = "pick_z_" + label;
  if (has_parameter(name) && get_parameter(name).as_double() >= 0.0) {
    return get_parameter(name).as_double();
  }
  const std::string change = "pick_z_change_" + label;
  return get_parameter("pick_z_offset").as_double() +
         (has_parameter(change) ? get_parameter(change).as_double() : 0.0);
}

double TaskManager::strengthFor(const std::string & label) const
{
  const std::string name = "magnet_strength_" + label;
  if (has_parameter(name) && get_parameter(name).as_double() >= 0.0) {
    return get_parameter(name).as_double();
  }
  return get_parameter("magnet_strength").as_double();
}

TaskManager::State TaskManager::handleIdle()
{
  const auto home = poseFromParams("home");
  if (!home) {
    return State::ERROR;
  }
  switch (runGoal(Manipulate::Goal::PURE_MOVE, *home, 0.0, "home", rescan_holding_)) {
    case GoalStatus::IN_PROGRESS: return State::IDLE;
    case GoalStatus::SUCCEEDED:   return State::LOCATING_TRAY;
    case GoalStatus::FAILED:      return retryOrError(State::IDLE, "home");
  }
  return State::ERROR;
}

std::optional<geometry_msgs::msg::PoseStamped> TaskManager::binScanPose()
{
  const auto frame = get_parameter("bin_scan_frame").as_string();
  const auto target = get_parameter("bin_scan_target").as_double_array();
  if (target.size() != 3) {
    RCLCPP_ERROR(get_logger(), "Set bin_scan_target to [x, y, z] in %s", frame.c_str());
    return std::nullopt;
  }
  tf2::Transform rack, tcp_cam;
  try {
    tf2::fromMsg(
      tf_buffer_->lookupTransform(base_frame_, frame, tf2::TimePointZero).transform, rack);
    tf2::fromMsg(
      tf_buffer_->lookupTransform(
        get_parameter("tcp_frame").as_string(), get_parameter("camera_frame").as_string(),
        tf2::TimePointZero).transform, tcp_cam);
  } catch (const tf2::TransformException & e) {
    RCLCPP_ERROR(get_logger(), "Bin scan pose: %s", e.what());
    return std::nullopt;
  }
  // Camera distance from the markers: as at the tray observe pose unless set
  double dist = get_parameter("bin_scan_distance").as_double();
  if (dist <= 0.0) {
    dist = get_parameter("observe_height").as_double() - tcp_cam.getOrigin().z();
  }
  const double tilt = get_parameter("bin_scan_tilt_deg").as_double() * M_PI / 180.0;
  const tf2::Matrix3x3 & R = rack.getBasis();
  const tf2::Vector3 rack_x = R.getColumn(0), rack_y = R.getColumn(1), rack_z = R.getColumn(2);
  const tf2::Vector3 marker = rack * tf2::Vector3(target[0], target[1], target[2]);
  // Camera axes (optical): z = viewing direction, towards the rack and down;
  // x = picture right = the operator's right facing the bins (rack -x); y = z x x
  const tf2::Vector3 view = -(std::cos(tilt) * rack_y + std::sin(tilt) * rack_z).normalized();
  const tf2::Vector3 right = -rack_x;
  const tf2::Vector3 down = view.cross(right);
  const tf2::Matrix3x3 cam_basis(
    right.x(), down.x(), view.x(),
    right.y(), down.y(), view.y(),
    right.z(), down.z(), view.z());
  const tf2::Transform cam(cam_basis, marker - dist * view);
  // The goal is the magnet face (TCP); the camera hangs off it on the tool
  const tf2::Transform tcp = cam * tcp_cam.inverse();

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = base_frame_;
  pose.header.stamp = now();
  tf2::toMsg(tcp, pose.pose);
  RCLCPP_INFO(
    get_logger(), "Bin scan pose: camera %.3f m from the middle marker, %.0f deg down; "
    "magnet at (%.3f, %.3f, %.3f)", dist, tilt * 180.0 / M_PI,
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z);
  return pose;
}

TaskManager::State TaskManager::handleScanningBins()
{
  if (!get_parameter("scan_bins").as_bool()) {
    scan_pending_ = false;
    return rescan_holding_ ? State::PLACING : State::MOVING_TO_TRAY;
  }

  // 1. Move so the wrist camera sees every bin's marker
  if (!scan_moved_) {
    if (!scan_pose_) {
      if (!tf_buffer_->canTransform(
          base_frame_, get_parameter("bin_scan_frame").as_string(), tf2::TimePointZero))
      {
        if (timedOut("locate_timeout")) {
          RCLCPP_ERROR(
            get_logger(), "Bin scan: no %s frame (rack not located; is scene_visualiser "
            "running?)", get_parameter("bin_scan_frame").as_string().c_str());
          return State::ERROR;
        }
        return State::SCANNING_BINS;
      }
      scan_pose_ = binScanPose();
      if (!scan_pose_) {
        return State::ERROR;
      }
    }
    switch (runGoal(Manipulate::Goal::PURE_MOVE, *scan_pose_, 0.0, "bin scan", rescan_holding_)) {
      case GoalStatus::IN_PROGRESS:
        return State::SCANNING_BINS;
      case GoalStatus::SUCCEEDED:
        scan_moved_ = true;
        arrived_at_ = now();
        return State::SCANNING_BINS;
      case GoalStatus::FAILED: {
          const auto next = retryOrError(State::SCANNING_BINS, "bin scan move");
          if (next == State::ERROR) {
            RCLCPP_ERROR(
              get_logger(), "Could not reach the bin scan pose (try another "
              "bin_scan_tilt_deg / bin_scan_distance)");
            return finishScan(State::ERROR);
          }
          return next;
        }
    }
  }

  // 2. Ask bin_tag_detector which marker is in each slot
  if (!scan_future_.valid()) {
    if (!scan_client_->service_is_ready()) {
      if ((now() - arrived_at_).seconds() > get_parameter("bin_scan_timeout").as_double()) {
        RCLCPP_ERROR(
          get_logger(), "Bin scan: %s not available (is bin_tags.launch.py running?)",
          scan_client_->get_service_name());
        return finishScan(State::ERROR);
      }
      return State::SCANNING_BINS;
    }
    scan_future_ = scan_client_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>()).share();
    scan_sent_at_ = now();
    return State::SCANNING_BINS;
  }
  if (scan_future_.wait_for(0s) != std::future_status::ready) {
    if ((now() - scan_sent_at_).seconds() > get_parameter("bin_scan_timeout").as_double()) {
      scan_client_->prune_pending_requests();
      RCLCPP_ERROR(get_logger(), "Bin scan: no answer from %s", scan_client_->get_service_name());
      return finishScan(State::ERROR);
    }
    return State::SCANNING_BINS;
  }
  const auto response = scan_future_.get();
  if (!response->success) {
    RCLCPP_ERROR(get_logger(), "Bin scan failed: %s", response->message.c_str());
    return finishScan(State::ERROR);
  }

  // 3. Every type's marker must be in a bin, or stop
  static const std::regex entry("\"(bin_\\d+)\"\\s*:\\s*(\\d+)");
  std::map<int, std::string> bin_of_marker;
  for (std::sregex_iterator it(response->message.begin(), response->message.end(), entry), end;
    it != end; ++it)
  {
    bin_of_marker[std::stoi((*it)[2].str())] = (*it)[1].str();
  }
  if (marker_of_.empty()) {
    RCLCPP_ERROR(
      get_logger(), "Bin scan: no marker list for the types (/cell/bin_marker_types; "
      "is scene_visualiser running?)");
    return finishScan(State::ERROR);
  }
  std::map<std::string, std::string> next;
  std::string missing;
  for (const std::string type : FASTENER_TYPES) {
    const auto id = marker_of_.find(type);
    const auto bin = id == marker_of_.end() ? bin_of_marker.end() : bin_of_marker.find(id->second);
    if (bin == bin_of_marker.end()) {
      missing += (missing.empty() ? "" : ", ") + type + " (marker " +
        (id == marker_of_.end() ? std::string("none set") : std::to_string(id->second)) + ")";
    } else {
      next[type] = bin->second;
    }
  }
  if (!missing.empty()) {
    RCLCPP_ERROR(
      get_logger(), "Bin scan: no bin found for %s - check the bins and their markers "
      "(Bins tab), then Start again. Seen: %s", missing.c_str(), response->message.c_str());
    return finishScan(State::ERROR);
  }
  bin_for_type_ = next;
  have_bin_labels_ = true;
  for (const std::string type : FASTENER_TYPES) {
    RCLCPP_INFO(
      get_logger(), "  %s -> %s (marker %d)", type.c_str(), next[type].c_str(), marker_of_[type]);
  }
  return finishScan(rescan_holding_ ? State::PLACING : State::MOVING_TO_TRAY);
}

TaskManager::State TaskManager::finishScan(State next)
{
  scan_moved_ = false;
  scan_pose_.reset();
  scan_future_ = {};
  scan_pending_ = false;
  return next;
}

void TaskManager::onBinLabels(const std_msgs::msg::String::SharedPtr msg)
{
  static const std::regex entry("\"(bin_\\d+)\"\\s*:\\s*\"([^\"]*)\"");
  std::map<std::string, std::string> next;
  for (std::sregex_iterator it(msg->data.begin(), msg->data.end(), entry), end; it != end; ++it) {
    if (!(*it)[2].str().empty()) {
      next[(*it)[2].str()] = (*it)[1].str();
    }
  }
  // A type with no bin (its marker was not in the last scan) is not placed
  // anywhere: PLACING stops with an error
  bin_for_type_ = next;
  have_bin_labels_ = true;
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
  publishTrayMesh();
  RCLCPP_INFO(get_logger(), "Tray located: %s", response->message.c_str());

  const auto centre = get_parameter("tray_centre").as_double_array();
  if (centre.size() != 2) {
    RCLCPP_ERROR(get_logger(), "Set tray_centre to [x, y] in the tray frame");
    return State::ERROR;
  }
  auto observe = trayPoseInBase(
    centre[0], centre[1], get_parameter("observe_height").as_double());
  if (!observe) {
    return State::ERROR;
  }
  // Shift the magnet so the camera, offset from it on the tool, is the one
  // above the tray centre
  {
    tf2::Vector3 off(0.0, 0.0, 0.0);
    try {
      const auto t = tf_buffer_->lookupTransform(
        get_parameter("tcp_frame").as_string(), get_parameter("camera_frame").as_string(),
        tf2::TimePointZero);
      off.setValue(t.transform.translation.x, t.transform.translation.y, 0.0);
    } catch (const tf2::TransformException &) {
      const auto xy = get_parameter("camera_offset_xy").as_double_array();
      if (xy.size() == 2) {off.setValue(xy[0], xy[1], 0.0);}
      RCLCPP_WARN(
        get_logger(), "No TF for the camera: using camera_offset_xy (%.3f, %.3f)",
        off.x(), off.y());
    }
    // Turn the tool about the vertical so the camera is on the far side of
    // the magnet (pointing away from the robot base): the magnet then sits
    // nearer the base, keeping the pose well inside the arm's reach.
    // The tool starts lined up with the tray. With observe_square_to_tray it
    // only turns by 0 or 180 deg, whichever is nearer to pointing away, so
    // the camera picture stays square to the tray
    const auto & q = observe->pose.orientation;
    tf2::Quaternion qt(q.x, q.y, q.z, q.w);
    tf2::Vector3 shift = tf2::quatRotate(qt, off);
    const double cx = observe->pose.position.x, cy = observe->pose.position.y;
    if (std::hypot(shift.x(), shift.y()) > 1e-3 && std::hypot(cx, cy) > 1e-3) {
      double turn_yaw = std::atan2(cy, cx) - std::atan2(shift.y(), shift.x());
      if (get_parameter("observe_square_to_tray").as_bool()) {
        turn_yaw = std::abs(std::remainder(turn_yaw, 2.0 * M_PI)) > M_PI / 2.0 ? M_PI : 0.0;
      }
      tf2::Quaternion turn;
      turn.setRPY(0.0, 0.0, turn_yaw);
      qt = turn * qt;
      qt.normalize();
      shift = tf2::quatRotate(qt, off);
      observe->pose.orientation.x = qt.x();
      observe->pose.orientation.y = qt.y();
      observe->pose.orientation.z = qt.z();
      observe->pose.orientation.w = qt.w();
    }
    observe->pose.position.x -= shift.x();
    observe->pose.position.y -= shift.y();
    RCLCPP_INFO(
      get_logger(), "Observe pose: camera over the tray centre (magnet moved %.3f, %.3f)",
      -shift.x(), -shift.y());
  }
  observe_pose_ = *observe;
  RCLCPP_INFO(
    get_logger(), "Tray found, observing from (%.3f, %.3f, %.3f)",
    observe_pose_.pose.position.x, observe_pose_.pose.position.y,
    observe_pose_.pose.position.z);
  // Start: read the bins' markers before the first pick (the rack is located now)
  if (scan_pending_) {return State::SCANNING_BINS;}
  return rescan_holding_ ? State::PLACING : State::MOVING_TO_TRAY;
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
      return retryOrError(State::MOVING_TO_TRAY, "observe");
  }
  return State::ERROR;
}

TaskManager::State TaskManager::handleDetecting()
{
  // Only trust a picture taken once the arm has stopped and settled, not one
  // from mid-move
  if (!haveFreshDetections()) {
    if (detectTimedOut()) {
      RCLCPP_ERROR(get_logger(), "No detections from the wrist camera");
      return State::ERROR;
    }
    return State::DETECTING;
  }

  count_before_pick_ = static_cast<int>(latest_detections_->detections.size());
  publishTrayCount("DETECTING");
  RCLCPP_INFO(get_logger(), "%d fasteners on tray", count_before_pick_);
  if (count_before_pick_ == 0) {
    return State::DONE;
  }
  if (!chooseTarget(*latest_detections_)) {
    return State::ERROR;
  }
  event("target " + target_.label);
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
    case GoalStatus::FAILED: {
      const State next = retryOrError(State::PICKING, "pick");
      if (next != State::ERROR) {
        return next;
      }
      // Out of retries: usually out of reach or blocked. Leave this part and
      // choose another from the observe pose
      RCLCPP_WARN(
        get_logger(), "Cannot pick %s at (%.3f, %.3f), skipping it", target_.label.c_str(),
        target_.pose.pose.position.x, target_.pose.pose.position.y);
      skipped_.push_back(target_.pose.pose.position);
      event("skip " + target_.label);
      return State::MOVING_TO_TRAY;
    }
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
      return retryOrError(State::RETURNING, "return");
  }
  return State::ERROR;
}

TaskManager::State TaskManager::handleVerifying()
{
  if (!haveFreshDetections()) {
    if (detectTimedOut()) {
      RCLCPP_ERROR(get_logger(), "No detections from the wrist camera");
      return State::ERROR;
    }
    return State::VERIFYING;
  }

  const int count_now = static_cast<int>(latest_detections_->detections.size());
  publishTrayCount("VERIFYING");
  if (count_now < count_before_pick_) {
    RCLCPP_INFO(get_logger(), "Pick verified, %d fasteners left on tray", count_now);
    failed_picks_ = 0;
    event("picked " + target_.label);
    return State::PLACING;
  }

  ++failed_picks_;
  event("pick_failed " + target_.label);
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

TaskManager::State TaskManager::handlePuttingBack()
{
  // Pick + put back test: the part goes back where it was picked, magnet on
  // until it is down there (MOVE_PLACE releases it at the pick pose)
  const double retract_dist = get_parameter("pick_retract_dist").as_double();
  switch (runGoal(Manipulate::Goal::MOVE_PLACE, target_.pose, retract_dist, "put back", true)) {
    case GoalStatus::IN_PROGRESS:
      return State::PLACING;
    case GoalStatus::SUCCEEDED:
      RCLCPP_INFO(get_logger(), "Put the %s back on the tray (pick test)", target_.label.c_str());
      return State::READY;
    case GoalStatus::FAILED:
      if (last_goal_error_.rfind("Linear retract failed", 0) == 0) {
        // Already released on the tray: don't place again, just get out
        RCLCPP_WARN(get_logger(), "%s put back, but the retract failed: going home",
          target_.label.c_str());
        const auto home = poseFromParams("home");
        if (home) {
          test_pose_ = *home;
          test_name_ = "home (after a failed retract)";
          test_op_ = Manipulate::Goal::PURE_MOVE;
          put_back_ = false;
          return State::TESTING;
        }
        return State::ERROR;
      }
      return retryOrError(State::PLACING, "put back");
  }
  return State::ERROR;
}

TaskManager::State TaskManager::handlePlacing()
{
  if (put_back_) {
    return handlePuttingBack();
  }
  auto bin = poseFromParams("place_" + target_.label);
  // The bin labels (ArUco tags / cell_layout.yaml, via /cell/bin_labels) say
  // which bin holds this type: an identity pose in that bin's place frame is
  // the target (from scene_visualiser)
  const auto tagged = bin_for_type_.find(target_.label);
  if (have_bin_labels_ && tagged == bin_for_type_.end()) {
    RCLCPP_ERROR(
      get_logger(), "No bin for %s (its marker was not in the last bin scan) - "
      "the part is still on the magnet", target_.label.c_str());
    return State::ERROR;
  }
  if (bin && tagged != bin_for_type_.end()) {
    bin->header.frame_id = tagged->second + get_parameter("bin_place_suffix").as_string();
    bin->pose = geometry_msgs::msg::Pose();
    bin->pose.orientation.w = 1.0;
  }
  if (bin) {
    bin = toBaseFrame(*bin);
  }
  if (!bin) {
    return State::ERROR;
  }
  if (!goal_future_.valid() && !result_future_.valid()) {
    RCLCPP_INFO(
      get_logger(), "Placing %s in %s", target_.label.c_str(),
      tagged != bin_for_type_.end() ? tagged->second.c_str() :
      get_parameter("place_" + target_.label + "_frame").as_string().c_str());
    event("place " + target_.label + " in " + (tagged != bin_for_type_.end() ? tagged->second :
      get_parameter("place_" + target_.label + "_frame").as_string()) + ", approach " +
      std::to_string(static_cast<int>(std::lround(
        get_parameter("place_retract_dist").as_double() * 1000.0))) + " mm");
  }
  const double retract_dist = get_parameter("place_retract_dist").as_double();
  switch (runGoal(Manipulate::Goal::MOVE_PLACE, *bin, retract_dist, "place", true)) {
    case GoalStatus::IN_PROGRESS: return State::PLACING;
    case GoalStatus::SUCCEEDED:
      ++sorted_[target_.label];
      event("sorted " + target_.label);
      publishSorted();
      if (one_cycle_) {
        RCLCPP_INFO(get_logger(), "Sorted one %s (sort_one test)", target_.label.c_str());
        return State::READY;
      }
      return State::MOVING_TO_TRAY;
    case GoalStatus::FAILED:
      if (last_goal_error_.rfind("Linear retract failed", 0) == 0) {
        // The magnet was already off in the bin: the part is placed. Don't
        // place again (and don't switch the magnet back on next to the part);
        // just get the arm out, via home
        ++sorted_[target_.label];
        event("sorted " + target_.label);
        publishSorted();
        RCLCPP_WARN(
          get_logger(), "%s placed, but the retract failed: backing out via home",
          target_.label.c_str());
        const auto home = poseFromParams("home");
        if (one_cycle_ && home) {
          RCLCPP_INFO(get_logger(), "Sorted one %s (sort_one test)", target_.label.c_str());
          test_pose_ = *home;
          test_name_ = "home (after a failed retract)";
          return State::TESTING;
        }
        recovering_ = true;   // home with the magnet off (not PLACING any more)
        return State::MOVING_TO_TRAY;
      }
      return retryOrError(State::PLACING, "place");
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
      last_goal_error_ = result.result ? result.result->message : "no result";
      RCLCPP_ERROR(
        get_logger(), "%s request failed: %s", what.c_str(), last_goal_error_.c_str());
      return GoalStatus::FAILED;
    }
    goal_retries_ = 0;
    return GoalStatus::SUCCEEDED;
  }

  if (goal_future_.valid()) {
    if (goal_future_.wait_for(0s) != std::future_status::ready) {
      // A lost goal response (DDS discovery race) would otherwise wait forever
      if ((now() - goal_sent_at_).seconds() > 10.0) {
        RCLCPP_ERROR(get_logger(), "%s: no answer from the manipulator in 10 s", what.c_str());
        goal_future_ = {};
        actuation_client_->async_cancel_all_goals();
        return GoalStatus::FAILED;
      }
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
    if ((now() - state_entered_).seconds() > 15.0) {
      RCLCPP_ERROR(
        get_logger(), "%s: the manipulator (manipulate action) is not running", what.c_str());
      return GoalStatus::FAILED;
    }
    return GoalStatus::IN_PROGRESS;
  }

  Manipulate::Goal goal;
  goal.operation = operation;
  goal.retract_dist = retract_dist;
  // Holding something = the current target's type (magnet_strength_<type>)
  goal.strength_percent = magnet_on ? static_cast<float>(strengthFor(target_.label)) : 0.0F;
  goal.target_pose = target;
  goal.target_pose.header.stamp = now();
  goal_future_ = actuation_client_->async_send_goal(goal);
  goal_sent_at_ = now();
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
  geometry_msgs::msg::PoseStamped pose, bool quiet) const
{
  if (pose.header.frame_id == base_frame_) {
    return pose;
  }
  if (pose.header.frame_id != tray_frame_) {
    // Any other frame (e.g. bin_0 from scene_visualiser) comes from TF
    pose.header.stamp = builtin_interfaces::msg::Time();
    try {
      return tf_buffer_->transform(pose, base_frame_);
    } catch (const tf2::TransformException & e) {
      if (!quiet) {
        RCLCPP_ERROR(
          get_logger(), "Cannot transform %s to %s: %s", pose.header.frame_id.c_str(),
          base_frame_.c_str(), e.what());
      }
      return std::nullopt;
    }
  }
  if (!tray_located_) {
    if (quiet) {return std::nullopt;}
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

std::optional<geometry_msgs::msg::Quaternion> TaskManager::screwAlignedToolDown(
  const std_msgs::msg::Header & header, const geometry_msgs::msg::Pose & detected) const
{
  // Screw direction in base: the detection's x axis, turned into base
  geometry_msgs::msg::PoseStamped axis;
  axis.header = header;
  axis.pose.orientation = detected.orientation;
  const auto in_base = toBaseFrame(axis);
  if (!in_base) {
    return std::nullopt;
  }
  const auto & o = in_base->pose.orientation;
  const tf2::Vector3 along =
    tf2::quatRotate(tf2::Quaternion(o.x, o.y, o.z, o.w).normalized(), tf2::Vector3(1, 0, 0));
  if (std::hypot(along.x(), along.y()) < 1e-6) {
    return std::nullopt;
  }
  const double screw_yaw = std::atan2(along.y(), along.x());

  // Camera's long side (picture x) in the tool frame, as an angle about the
  // tool's z. Falls back to the tool's own x (the URDF mounts the camera with
  // no turn) when there is no TF
  double cam_yaw = 0.0;
  try {
    const auto t = tf_buffer_->lookupTransform(
      get_parameter("tcp_frame").as_string(), get_parameter("camera_frame").as_string(),
      tf2::TimePointZero);
    const auto & r = t.transform.rotation;
    const tf2::Vector3 cam_x =
      tf2::quatRotate(tf2::Quaternion(r.x, r.y, r.z, r.w), tf2::Vector3(1, 0, 0));
    if (std::hypot(cam_x.x(), cam_x.y()) > 1e-6) {
      cam_yaw = std::atan2(cam_x.y(), cam_x.x());
    }
  } catch (const tf2::TransformException &) {
  }
  cam_yaw += get_parameter("camera_long_axis_offset_deg").as_double() * M_PI / 180.0;

  // Tool down = Rz(turn) * Rx(pi). Rx(pi) mirrors a tool-frame angle a to -a,
  // so a direction at cam_yaw on the tool lies at turn - cam_yaw in base.
  // Want that = screw_yaw; a screw looks the same turned 180 deg, so use the
  // turn within 90 deg of plain tool-down (smallest wrist turn)
  double turn = std::remainder(screw_yaw + cam_yaw, 2.0 * M_PI);
  if (turn > M_PI / 2.0) {
    turn -= M_PI;
  } else if (turn < -M_PI / 2.0) {
    turn += M_PI;
  }
  geometry_msgs::msg::Quaternion q;
  q.x = std::cos(turn / 2.0);
  q.y = std::sin(turn / 2.0);
  q.z = 0.0;
  q.w = 0.0;
  RCLCPP_INFO(
    get_logger(), "Screw at %.0f deg (base): wrist turned %.0f deg so the camera lies along it",
    screw_yaw * 180.0 / M_PI, turn * 180.0 / M_PI);
  return q;
}

std::optional<std::size_t> TaskManager::nearestDetection(
  const Detections & detections, bool quiet, int & skipped, bool & failed) const
{
  const double skip_radius = get_parameter("skip_radius").as_double();
  std::optional<std::size_t> best;
  double best_dist = 0.0;
  skipped = 0;
  failed = false;
  for (std::size_t i = 0; i < detections.detections.size(); ++i) {
    const auto & detection = detections.detections[i];
    if (detection.results.empty()) {
      continue;
    }
    // Where it would be picked, in base: the detection's tray position at
    // the pick height for its type (orientation does not change the place)
    geometry_msgs::msg::PoseStamped seen;
    seen.header = detections.header;
    seen.pose.position = detection.results[0].pose.pose.position;
    seen.pose.position.z = pickZFor(detection.results[0].hypothesis.class_id);
    seen.pose.orientation.w = 1.0;
    const auto in_base = toBaseFrame(seen, quiet);
    if (!in_base) {
      failed = true;
      return std::nullopt;
    }
    const auto & p = in_base->pose.position;
    const bool given_up = std::any_of(
      skipped_.begin(), skipped_.end(), [&](const geometry_msgs::msg::Point & q) {
        return std::hypot(p.x - q.x, p.y - q.y) < skip_radius;
      });
    if (given_up) {
      ++skipped;
      continue;
    }
    const double dist = std::hypot(p.x, p.y);
    if (!best || dist < best_dist) {
      best = i;
      best_dist = dist;
    }
  }
  return best;
}

bool TaskManager::chooseTarget(const Detections & detections)
{
  int skipped = 0;
  bool failed = false;
  const auto index = nearestDetection(detections, false, skipped, failed);
  if (failed) {
    return false;
  }
  if (!index) {
    RCLCPP_ERROR(
      get_logger(), "No usable detections to pick from (%d skipped as unreachable)", skipped);
    return false;
  }
  const auto & detection = detections.detections[*index];
  const std::string & label = detection.results[0].hypothesis.class_id;

  // The cameras only measure where the fastener is on the tray; the pick
  // height (per type: pick_z_<type>) and tool-down orientation are set
  // here, in the detection's frame
  geometry_msgs::msg::PoseStamped seen;
  seen.header = detections.header;
  seen.pose.position = detection.results[0].pose.pose.position;
  seen.pose.position.z = pickZFor(label);
  seen.pose.orientation = toolDownAlongTray();

  auto pick_pose = toBaseFrame(seen);
  if (!pick_pose) {
    return false;
  }
  if (detections.header.frame_id != tray_frame_) {
    // A frame from TF (e.g. tray_markers, the fastener detector's frame):
    // plain tool-down in base, the smallest wrist turn from home
    pick_pose->pose.orientation = toolDown();
  }
  if (label == "hex_screw" && get_parameter("align_screw_with_camera").as_bool()) {
    if (const auto q = screwAlignedToolDown(seen.header, detection.results[0].pose.pose)) {
      pick_pose->pose.orientation = *q;
    }
  }
  target_ = targetFrom(detections, *index, *pick_pose);
  return true;
}

TaskManager::Target TaskManager::targetFrom(
  const Detections & detections, std::size_t index,
  const geometry_msgs::msg::PoseStamped & pick_pose) const
{
  const auto & detection = detections.detections[index];
  Target t{detection.results[0].hypothesis.class_id, pick_pose};
  t.seen_frame = detections.header.frame_id;
  t.seen_x = detection.results[0].pose.pose.position.x;
  t.seen_y = detection.results[0].pose.pose.position.y;
  // the detector puts the measured thickness in the box height (m)
  t.thickness_mm = detection.bbox.size.z > 0.0 ? detection.bbox.size.z * 1000.0 : -1.0;
  return t;
}

void TaskManager::publishNextPick()
{
  // What DETECTING would choose from the latest detections (the same rule:
  // nearest the robot base, given-up parts left out), while no pick is
  // under way. Quiet: no log lines when the tray is not located yet
  if (!latest_detections_ || target_active_) {
    return;
  }
  int skipped = 0;
  bool failed = false;
  const auto index = nearestDetection(*latest_detections_, true, skipped, failed);
  std::string json;
  if (failed || !index) {
    json = std::string("{\"active\": false, \"status\": \"") +
      (failed ? "tray not located yet" :
      latest_detections_->detections.empty() ? "no parts seen" : "all parts given up") + "\"}";
  } else {
    const auto & d = latest_detections_->detections[*index];
    geometry_msgs::msg::PoseStamped seen;
    seen.header = latest_detections_->header;
    seen.pose.position = d.results[0].pose.pose.position;
    seen.pose.position.z = pickZFor(d.results[0].hypothesis.class_id);
    seen.pose.orientation.w = 1.0;
    const auto in_base = toBaseFrame(seen, true);
    if (!in_base) {return;}
    json = targetJson(targetFrom(*latest_detections_, *index, *in_base), 0, true, "next");
  }
  if (json == next_pick_json_) {
    return;     // latched: only send changes
  }
  next_pick_json_ = json;
  std_msgs::msg::String msg;
  msg.data = json;
  next_pick_pub_->publish(msg);
}

rclcpp::Time TaskManager::settledAt() const
{
  return arrived_at_ + rclcpp::Duration::from_seconds(get_parameter("settle_time").as_double());
}

bool TaskManager::haveFreshDetections() const
{
  return latest_detections_ && rclcpp::Time(latest_detections_->header.stamp) >= settledAt();
}

bool TaskManager::detectTimedOut() const
{
  return (now() - settledAt()).seconds() > get_parameter("detect_timeout").as_double();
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
    case State::SCANNING_BINS:
      return "SCANNING_BINS";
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
    case State::READY:
      return "READY";
    case State::TESTING:
      return "TESTING";
  }
  return "UNKNOWN";
}


// ------------------------------------------------------------------ //
// Operator control (RViz control panel)

bool TaskManager::idleForTests() const
{
  return ur5e_state_ == State::READY || ur5e_state_ == State::DONE ||
         ur5e_state_ == State::ERROR;
}

void TaskManager::publishStatus()
{
  std_msgs::msg::String msg;
  msg.data = toString(ur5e_state_);
  if (ur5e_state_ == State::TESTING) {msg.data += " " + test_name_;}
  if (stop_requested_) {msg.data += " (stopping after this fastener)";}
  state_pub_->publish(msg);

  // The type on the magnet (for RViz), from the pick until it is placed;
  // VERIFYING drops it again if camera 1 still sees the part on the tray
  std_msgs::msg::String held;
  if (ur5e_state_ == State::RETURNING || ur5e_state_ == State::VERIFYING ||
    ur5e_state_ == State::PLACING || rescan_holding_)
  {
    held.data = target_.label;
  }
  held_pub_->publish(held);
}

void TaskManager::publishTrayCount(const std::string & when)
{
  if (!latest_detections_) {return;}
  std::map<std::string, int> n;
  for (const std::string type : FASTENER_TYPES) {n[type] = 0;}
  int total = 0;
  for (const auto & d : latest_detections_->detections) {
    if (!d.results.empty()) {++n[d.results[0].hypothesis.class_id];}
    ++total;
  }
  std::string json = "{";
  for (const auto & kv : n) {json += "\"" + kv.first + "\": " + std::to_string(kv.second) + ", ";}
  json += "\"total\": " + std::to_string(total) + ", \"when\": \"" + when + "\"}";
  std_msgs::msg::String msg;
  msg.data = json;
  tray_count_pub_->publish(msg);
  tray_pieces_pub_->publish(*latest_detections_);
}

void TaskManager::event(const std::string & text)
{
  std_msgs::msg::String msg;
  msg.data = text;
  event_pub_->publish(msg);

  // /task_manager/target follows the same events
  const auto starts = [&text](const char * p) {return text.rfind(p, 0) == 0;};
  if (starts("target ")) {
    ++target_seq_;
    publishTarget(true, "chosen");
  } else if (starts("sorted ")) {
    publishTarget(false, "sorted");
  } else if (target_active_) {
    if (starts("picked ")) {publishTarget(false, "picked - on the magnet");}
    else if (starts("pick_failed ")) {publishTarget(false, "pick failed");}
    else if (starts("skip ")) {publishTarget(false, "skipped - cannot be picked");}
    else if (starts("abort")) {publishTarget(false, "aborted");}
    else if (starts("error")) {publishTarget(false, "error");}
    else if (starts("ready") || starts("done")) {publishTarget(false, text);}
  }
}

void TaskManager::publishTarget(bool active, const std::string & status)
{
  target_active_ = active;
  std_msgs::msg::String msg;
  msg.data = targetJson(target_, target_seq_, active, status);
  target_pub_->publish(msg);
  if (!active) {
    next_pick_json_.clear();    // the preview may now point elsewhere
    publishNextPick();
  }
}

std::string TaskManager::targetJson(
  const Target & t, int seq, bool active, const std::string & status) const
{
  const auto & p = t.pose.pose.position;
  char thick[32] = "null";
  if (t.thickness_mm >= 0.0) {
    std::snprintf(thick, sizeof(thick), "%.2f", t.thickness_mm);
  }
  char buf[512];
  std::snprintf(
    buf, sizeof(buf),
    "{\"seq\": %d, \"active\": %s, \"status\": \"%s\", \"label\": \"%s\", "
    "\"thickness_mm\": %s, \"frame\": \"%s\", \"x\": %.4f, \"y\": %.4f, "
    "\"base\": [%.4f, %.4f, %.4f]}",
    seq, active ? "true" : "false", status.c_str(), t.label.c_str(), thick,
    t.seen_frame.c_str(), t.seen_x, t.seen_y, p.x, p.y, p.z);
  return buf;
}

void TaskManager::publishSorted()
{
  std::string json = "{";
  for (const std::string type : FASTENER_TYPES) {
    if (json.size() > 1) {json += ", ";}
    json += "\"" + type + "\": " + std::to_string(sorted_[type]);
  }
  std_msgs::msg::String msg;
  msg.data = json + "}";
  sorted_pub_->publish(msg);
}

void TaskManager::onCommand(
  const std::shared_ptr<TaskCommand::Request> req,
  std::shared_ptr<TaskCommand::Response> res)
{
  const std::string cmd = req->command;
  res->success = true;
  auto refuse = [&res](const std::string & why) {
      res->success = false;
      res->message = why;
    };
  const bool busy = !idleForTests();

  if (cmd == "stop") {
    if (!busy) {return refuse("not running");}
    stop_requested_ = true;
    res->message = "stopping after the current fastener";
  } else if (cmd == "abort") {
    event("abort");
    actuation_client_->async_cancel_all_goals();
    goal_future_ = {};
    result_future_ = {};
    recovering_ = false;
    transitionTo(State::READY);
    // Magnet off as well (the manipulator also switches it off when its goal
    // is cancelled; this covers the time between goals, e.g. holding a part)
    if (magnet_client_->service_is_ready()) {
      auto off = std::make_shared<custom_interfaces::srv::SetMagnet::Request>();
      off->strength_percent = 0.0F;
      magnet_client_->async_send_request(
        off, [this](rclcpp::Client<custom_interfaces::srv::SetMagnet>::SharedFuture f) {
          const auto r = f.get();
          if (r->success) {
            RCLCPP_WARN(get_logger(), "Abort: magnet off");
          } else {
            RCLCPP_ERROR(get_logger(), "Abort: magnet off FAILED: %s", r->message.c_str());
          }
        });
      res->message = "arm move cancelled, magnet off (a held part drops)";
    } else {
      res->message = "arm move cancelled - /set_magnet not available, magnet may still be on";
      RCLCPP_ERROR(get_logger(), "Abort: /set_magnet not available, magnet NOT switched off");
    }
    RCLCPP_WARN(get_logger(), "Aborted by the operator");
  } else if (cmd == "reset") {
    if (busy) {return refuse("busy - stop or abort first");}
    failed_picks_ = 0;
    transitionTo(State::READY);
    res->message = "ready";
  } else if (cmd == "reset_counts") {
    for (auto & kv : sorted_) {kv.second = 0;}
    publishSorted();
    res->message = "sorted counters cleared";
  } else if (busy) {
    return refuse("busy (" + toString(ur5e_state_) + ") - stop first");
  } else if (cmd == "start") {
    failed_picks_ = 0;
    scan_pending_ = true;
    event("start");
    transitionTo(State::IDLE);
    res->message = "sorting started";
  } else if (cmd == "locate") {
    tray_located_ = false;
    stop_at_ = State::MOVING_TO_TRAY;
    transitionTo(State::LOCATING_TRAY);
    res->message = "locating tray and rack";
  } else if (cmd == "observe") {
    stop_at_ = State::DETECTING;
    transitionTo(tray_located_ ? State::MOVING_TO_TRAY : State::LOCATING_TRAY);
    res->message = "moving above the tray";
  } else if (cmd == "scan_bins") {
    if (!get_parameter("scan_bins").as_bool()) {return refuse("scan_bins is false");}
    scan_pending_ = true;
    stop_at_ = State::MOVING_TO_TRAY;
    transitionTo(State::LOCATING_TRAY);
    res->message = "locating, then reading the bin markers";
  } else if (cmd == "pick_return") {
    failed_picks_ = 0;
    one_cycle_ = true;
    put_back_ = true;
    transitionTo(tray_located_ ? State::MOVING_TO_TRAY : State::LOCATING_TRAY);
    res->message = "picking one fastener and putting it back";
  } else if (cmd == "sort_one") {
    failed_picks_ = 0;
    one_cycle_ = true;
    transitionTo(tray_located_ ? State::MOVING_TO_TRAY : State::LOCATING_TRAY);
    res->message = "sorting one fastener";
  } else if (cmd == "home") {
    const auto home = poseFromParams("home");
    if (!home) {return refuse("no home_pose");}
    test_pose_ = *home;
    test_name_ = "home";
    test_op_ = Manipulate::Goal::PURE_MOVE;
    transitionTo(State::TESTING);
    res->message = "moving home";
  } else if (cmd.rfind("bin:", 0) == 0) {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "bin_" + cmd.substr(4) + get_parameter("bin_place_suffix").as_string();
    // place_retract_dist back along the approach (the frame's z), as MOVE_PLACE would
    p.pose.position.z = -get_parameter("place_retract_dist").as_double();
    p.pose.orientation.w = 1.0;
    const auto in_base = toBaseFrame(p);
    if (!in_base) {return refuse("no TF for " + p.header.frame_id);}
    test_pose_ = *in_base;
    test_name_ = cmd;
    test_op_ = Manipulate::Goal::PURE_MOVE;
    transitionTo(State::TESTING);
    res->message = "moving above " + p.header.frame_id;
  } else if (cmd.rfind("insert:", 0) == 0) {
    // The real place move (approach, straight in, straight back out) with the
    // magnet off: checks the slot clearance without a part
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "bin_" + cmd.substr(7) + get_parameter("bin_place_suffix").as_string();
    p.pose.orientation.w = 1.0;
    const auto in_base = toBaseFrame(p);
    if (!in_base) {return refuse("no TF for " + p.header.frame_id);}
    test_pose_ = *in_base;
    test_name_ = cmd;
    test_op_ = Manipulate::Goal::MOVE_PLACE;
    test_retract_ = get_parameter("place_retract_dist").as_double();
    transitionTo(State::TESTING);
    res->message = "inserting into " + p.header.frame_id + " and back out (magnet off)";
  } else {
    return refuse("unknown command '" + cmd + "'");
  }
  RCLCPP_INFO(get_logger(), "Operator: %s -> %s", cmd.c_str(), res->message.c_str());
}

TaskManager::State TaskManager::handleTesting()
{
  const double retract = test_op_ == Manipulate::Goal::PURE_MOVE ? 0.0 : test_retract_;
  switch (runGoal(test_op_, test_pose_, retract, test_name_, false)) {
    case GoalStatus::IN_PROGRESS: return State::TESTING;
    case GoalStatus::SUCCEEDED:
      RCLCPP_INFO(get_logger(), "Test '%s' done", test_name_.c_str());
      return State::READY;
    case GoalStatus::FAILED:
      RCLCPP_ERROR(get_logger(), "Test '%s' failed", test_name_.c_str());
      return State::READY;
  }
  return State::READY;
}

void TaskManager::onLiveTray(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  // Only once LOCATING_TRAY has set the tray frame (and never in simulation,
  // where there is no overhead camera)
  if (!tray_located_ || use_sim_ || msg->header.frame_id != tray_tf_.header.frame_id) {
    return;
  }
  const auto & now_t = tray_tf_.transform;
  const auto yaw_of = [](double z, double w) { return 2.0 * std::atan2(z, w); };
  const double moved = std::hypot(
    msg->pose.position.x - now_t.translation.x, msg->pose.position.y - now_t.translation.y);
  const double turned = std::abs(std::remainder(
    yaw_of(msg->pose.orientation.z, msg->pose.orientation.w) -
    yaw_of(now_t.rotation.z, now_t.rotation.w), 2.0 * M_PI));
  if (moved < get_parameter("live_tray_min_move").as_double() &&
    turned < get_parameter("live_tray_min_turn_deg").as_double() * M_PI / 180.0)
  {
    return;
  }

  tray_tf_.header.stamp = now();
  tray_tf_.transform.translation.x = msg->pose.position.x;
  tray_tf_.transform.translation.y = msg->pose.position.y;
  tray_tf_.transform.translation.z = msg->pose.position.z;
  tray_tf_.transform.rotation = msg->pose.orientation;
  tray_tf_broadcaster_->sendTransform(tray_tf_);
  publishTrayMesh();
  RCLCPP_INFO(
    get_logger(), "Tray moved %.0f mm, %.1f deg: now at (%.3f, %.3f)", moved * 1000.0,
    turned * 180.0 / M_PI, msg->pose.position.x, msg->pose.position.y);
}

void TaskManager::publishTrayMesh()
{
  tf2::Quaternion q(
    tray_tf_.transform.rotation.x, tray_tf_.transform.rotation.y,
    tray_tf_.transform.rotation.z, tray_tf_.transform.rotation.w);
  tf2::Quaternion turn;
  turn.setRPY(0.0, 0.0, get_parameter("tray_mesh_yaw").as_double());
  q = q * turn;
  q.normalize();
  geometry_msgs::msg::PoseStamped p;
  p.header.stamp = now();
  p.header.frame_id = tray_tf_.header.frame_id;
  p.pose.position.x = tray_tf_.transform.translation.x;
  p.pose.position.y = tray_tf_.transform.translation.y;
  p.pose.position.z = tray_tf_.transform.translation.z;
  p.pose.orientation.x = q.x();
  p.pose.orientation.y = q.y();
  p.pose.orientation.z = q.z();
  p.pose.orientation.w = q.w();
  tray_mesh_pub_->publish(p);
}
