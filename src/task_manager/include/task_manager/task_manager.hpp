#ifndef TASK_MANAGER__TASK_MANAGER_HPP_
#define TASK_MANAGER__TASK_MANAGER_HPP_

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "custom_interfaces/action/manipulate.hpp"
#include "custom_interfaces/srv/locate_tray.hpp"
#include "custom_interfaces/srv/set_magnet.hpp"
#include "custom_interfaces/srv/task_command.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection3_d_array.hpp"

/**
 * @brief Coordinates perception and actuation to pick and sort fasteners.
 *
 * Two cameras:
 *  1. The arm starts at home_pose, clear of the overhead camera's view.
 *  2. The /locate_tray service takes a picture with the overhead camera, warps
 *     it top-down and returns the tray centre and yaw. The node publishes it
 *     as the tray frame (base_frame -> tray_frame, origin at the tray centre).
 *     The same picture places the bin rack.
 *  2b. On Start only: the wrist camera reads the bins' ArUco markers from the
 *     bin scan pose (in front of the rack, looking down at it), and each type
 *     is sent to the bin carrying its marker. A type's marker missing = ERROR.
 *  3. The observation pose is computed from that: above the tray centre at
 *     observe_height, tool down, turned to match the tray's yaw.
 *  4. The arm moves there and the wrist camera detects the fasteners up close
 *     (vision_msgs/Detection3DArray in the tray frame).
 *  5. Pick one, return to the observation pose and re-detect to verify, then
 *     place it in the bin for its type. Repeat until the tray is empty.
 *
 * Workspace guard: while /workspace_guard/stop is true (webcam 2 sees a
 * person's arm inside the global ArUco marker area) or its heartbeat is lost,
 * the state machine pauses. The manipulator halts the arm itself and aborts
 * the goal with "SAFETY STOP"; that is not treated as a failure - once the
 * area is clear the current state resumes and its goal is sent again.
 *
 * With use_sim, the node fakes both camera inputs (the /locate_tray service and
 * the detections) so the whole loop can be tested in RViz without cameras.
 */
class TaskManager : public rclcpp::Node
{
public:
  /**
   * @brief Creates the "task_manager" node in the IDLE state.
   *
   * Declares the parameters, sets up the "manipulate" action client, the
   * /locate_tray client and the detections subscription, starts the simulated
   * cameras if use_sim is set, then starts a 1 s timer that drives the state
   * machine.
   */
  TaskManager();

private:
  enum class State
  {
    IDLE,             // Moving to home_pose, clear of the overhead camera's view
    LOCATING_TRAY,    // Waiting for the overhead camera's tray transform
    SCANNING_BINS,    // Start only: wrist camera reads the bins' ArUco markers
    MOVING_TO_TRAY,   // Moving to the observation pose above the tray centre
    DETECTING,        // Reading the wrist camera and choosing a fastener to pick
    PICKING,          // Sending a MOVE_PICK goal to actuation and waiting for it
    RETURNING,        // Moving back to the observation pose holding the fastener
    VERIFYING,        // Re-detecting to check the fastener left the tray
    PLACING,          // Sending a MOVE_PLACE goal to the bin for its type
    DONE,             // Task complete, the tray is empty
    ERROR,            // Task failed, no more progress possible
    READY,            // Waiting for an operator command (start / a test)
    TESTING           // Running a single test move from the control panel
  };

  /// Progress of an actuation goal started by runGoal().
  enum class GoalStatus
  {
    IN_PROGRESS,      // Goal sent or accepted, waiting for the result
    SUCCEEDED,        // Goal finished successfully
    FAILED            // Goal was invalid, rejected, aborted or canceled
  };

  /// A fastener chosen to pick.
  struct Target
  {
    std::string label;                      // Type, e.g. "hex_screw"; picks the bin
    geometry_msgs::msg::PoseStamped pose;   // Where to pick it, in base_frame
    // What the camera reported: its position in the detections' frame (m)
    // and the thickness the wrist depth measured (washers / nuts; the
    // detection's bbox.size.z), -1 = not measured
    std::string seen_frame{};
    double seen_x{0.0}, seen_y{0.0};
    double thickness_mm{-1.0};
  };

  /// RViz only: a fastener on the simulated tray, in the tray frame.
  struct SimFastener
  {
    std::string label;
    double x;
    double y;
  };

  /**
   * @brief Runs one step of the state machine.
   *
   * Calls the handler for the current state and transitions if the handler
   * returns a different state. Does nothing in the DONE and ERROR states.
   */
  void tick();

  /**
   * @brief Logs the transition, sets the current state to @p next and records
   *        when it was entered (for timeouts).
   */
  void transitionTo(State next);

  /**
   * @brief True while the workspace guard says the arm must not move: its
   *        last message was true, or (once heard from) it has gone quiet for
   *        longer than workspace_guard_timeout.
   */
  bool guardStopActive() const;

  /**
   * @brief Returns the name of @p state as a string, for logging.
   */
  static std::string toString(State state);

  /**
   * @brief IDLE: sends a PURE_MOVE goal to move the arm to home_pose.
   * @return IDLE while moving, LOCATING_TRAY once there, or ERROR if
   *         home_pose is invalid or the goal is rejected or fails.
   */
  State handleIdle();

  /**
   * @brief LOCATING_TRAY: asks the overhead camera where the tray is, via the
   *        /locate_tray service, without blocking.
   *
   * The first tick sends the request (once the service is up); later ticks
   * check for the response. A failed attempt (e.g. a marker hidden) is
   * retried with a new picture. On success the tray pose becomes the tray
   * frame and the observation pose is computed from it.
   * @return LOCATING_TRAY while waiting or retrying, MOVING_TO_TRAY once the
   *         tray is found, or ERROR after locate_timeout seconds.
   */
  State handleLocatingTray();

  /**
   * @brief MOVING_TO_TRAY: sends a PURE_MOVE goal to the observation pose and
   *        records when the arm arrived, so only images taken settle_time s
   *        later are trusted.
   * @return MOVING_TO_TRAY while moving, DETECTING once there, or ERROR if the
   *         goal is rejected or fails.
   */
  State handleMovingToTray();

  /**
   * @brief DETECTING: waits for a wrist camera image taken settle_time s after
   *        the arm stopped, counts the fasteners and chooses one to pick.
   *
   * The count is kept so VERIFYING can tell whether the pick worked.
   * @return DETECTING while waiting, DONE if the tray is empty, PICKING once a
   *         target is chosen, or ERROR if none comes within detect_timeout s
   *         (after the settle) or the target cannot be transformed to base_frame.
   */
  State handleDetecting();

  /**
   * @brief PICKING: sends a MOVE_PICK goal at the chosen target and waits for it.
   * @return PICKING while in progress (and while retrying a failed goal),
   *         RETURNING once the motion finishes, or MOVING_TO_TRAY to choose
   *         another part once the retries run out: this one is added to
   *         skipped_ (e.g. out of reach).
   */
  State handlePicking();

  /**
   * @brief RETURNING: moves back to the observation pose so the wrist camera
   *        can see the tray again, and records when the arm arrived.
   * @return RETURNING while moving, VERIFYING once there, or ERROR if the goal
   *         is rejected or fails.
   */
  State handleReturning();

  /**
   * @brief VERIFYING: re-detects (with an image taken settle_time s after the
   *        arm stopped) and checks the tray count went down.
   *
   * A successful MOVE_PICK only means the arm moved; the magnet may have
   * dropped the fastener. The pick worked only if the tray count went down.
   * @return VERIFYING while waiting for a fresh image, PLACING if the count
   *         went down, DETECTING to choose again and retry if it did not, or
   *         ERROR after max_pick_attempts failed picks or detect_timeout.
   */
  State handleVerifying();

  /**
   * @brief PLACING: sends a MOVE_PLACE goal to the bin for the target's type
   *        (parameter place_<label>_pose).
   * @return PLACING while in progress, MOVING_TO_TRAY once placed, or ERROR if
   *         there is no bin for the type or the goal is rejected or fails.
   */
  State handlePlacing();

  /**
   * @brief SCANNING_BINS (after LOCATING_TRAY, on Start only): moves the wrist
   *        camera to the bin scan pose (binScanPose()), asks bin_tag_detector
   *        (/bin_tags/scan) which marker is in each bin slot, and sends each
   *        fastener type to the bin carrying its marker (/cell/bin_marker_types).
   * @return MOVING_TO_TRAY when every type has a bin (or scan_bins is false),
   *         ERROR if the pose can't be reached, the scan fails or a type's
   *         marker is not seen.
   */
  State handleScanningBins();

  /// PLACING in the pick + put back test: the part back to its pick pose.
  State handlePuttingBack();

  /**
   * @brief Bin scan pose of the magnet face, in base: the wrist camera
   *        bin_scan_distance from bin_scan_target (middle bin's marker, in
   *        bin_scan_frame), bin_scan_tilt_deg down from horizontal, looking at
   *        the rack front with the picture upright.
   */
  std::optional<geometry_msgs::msg::PoseStamped> binScanPose();

  /// Clears the bin scan's progress and returns @p next.
  State finishScan(State next);

  /// /cell/bin_labels (JSON {"bin_0": "hex_screw", ...}) -> bin_for_type_
  void onBinLabels(const std_msgs::msg::String::SharedPtr msg);

  /**
   * @brief Called by a state handler when its goal FAILED. Retries the goal (by
   *        staying in @p current, so runGoal() sends it again) up to
   *        max_goal_retries times in a row, then gives up.
   * @return @p current to retry, or ERROR.
   */
  State retryOrError(State current, const std::string & what);

  /// Pick height (m above the tray surface) for fastener type @p label:
  /// pick_z_<label> if set (>= 0), otherwise pick_z_offset +
  /// pick_z_change_<label> (washer: -0.008, 8 mm lower than the rest).
  double pickZFor(const std::string & label) const;
  /// Magnet strength in % for fastener type @p label: magnet_strength_<label>
  /// if set (>= 0), otherwise magnet_strength.
  double strengthFor(const std::string & label) const;

  using Manipulate = custom_interfaces::action::Manipulate;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Manipulate>;
  using Detections = vision_msgs::msg::Detection3DArray;

  /**
   * @brief Sends one actuation goal and tracks it across ticks without blocking.
   *
   * Call it once per tick from a state handler. The first call sends the goal
   * (once the action server is ready); later calls check whether it has been
   * accepted and finished, and ignore @p target. Only one goal can be active
   * at a time.
   *
   * @param operation    Manipulate::Goal operation (PURE_MOVE, MOVE_PICK, ...).
   * @param target       Pose to move to.
   * @param retract_dist Retract distance in m (must be > 0 for pick/place).
   * @param what         Name of the goal, for log messages.
   * @param magnet_on    Whether the magnet is on for this goal: PURE_MOVE keeps
   *                     it at that strength while moving, MOVE_PICK turns it on
   *                     at the target, MOVE_PLACE holds it until the target.
   *                     The strength is the magnet_strength parameter (%).
   * @return IN_PROGRESS until the goal finishes, then SUCCEEDED or FAILED.
   */
  GoalStatus runGoal(
    uint8_t operation, const geometry_msgs::msg::PoseStamped & target,
    double retract_dist, const std::string & what, bool magnet_on);

  /**
   * @brief Builds a fixed pose from the "<name>_pose" ([x, y, z, qx, qy, qz, qw])
   *        and "<name>_frame" parameters, e.g. home or a bin.
   * @return The pose, or nothing (and logs why) if either parameter is missing
   *         or the pose does not have 7 values.
   */
  std::optional<geometry_msgs::msg::PoseStamped> poseFromParams(const std::string & name) const;

  /**
   * @brief Returns a tool-down pose at (@p x, @p y, @p z) in the tray frame,
   *        transformed to base_frame, with the tool lined up with the tray
   *        (see toolDownAlongTray()).
   * @return The pose, or nothing (and logs why) if the transform is unavailable.
   */
  std::optional<geometry_msgs::msg::PoseStamped> trayPoseInBase(double x, double y, double z) const;

  /**
   * @brief Tool-down orientation in the tray frame, lined up with the tray.
   *
   * The tray is symmetric, so the tool can face either way along it (the
   * tray's yaw, or that + 180 deg). Returns whichever is within 90 deg of the
   * base frame's tool-down (as at home), so the wrist turns as little as
   * possible.
   */
  geometry_msgs::msg::Quaternion toolDownAlongTray() const;

  /**
   * @brief Transforms @p pose from the tray frame (or base_frame) to base_frame,
   *        using the tray pose found in LOCATING_TRAY (the tray does not move
   *        during the task).
   * @return The pose, or nothing (and logs why) if it is in another frame or
   *         the tray has not been located yet.
   */
  std::optional<geometry_msgs::msg::PoseStamped> toBaseFrame(
    geometry_msgs::msg::PoseStamped pose, bool quiet = false) const;

  /**
   * @brief Chooses the detection closest to the robot base and stores it in
   *        target_, at the tray surface plus pick_z_offset, tool down, in
   *        base_frame. Closest first: it is the easiest to reach, and the arm
   *        does not reach over the other parts. Parts already given up on
   *        (skipped_, within skip_radius) are left out.
   * @return False if there is nothing left to pick or it cannot be transformed.
   */
  bool chooseTarget(const Detections & detections);
  /**
   * @brief The rule chooseTarget() uses: index of the detection nearest the
   *        robot base (pick position in base_frame), leaving out given-up
   *        parts. failed = a detection could not be put in base_frame
   *        (logged unless quiet). Nothing if no part is left.
   */
  std::optional<std::size_t> nearestDetection(
    const Detections & detections, bool quiet, int & skipped, bool & failed) const;
  Target targetFrom(
    const Detections & detections, std::size_t index,
    const geometry_msgs::msg::PoseStamped & pick_pose) const;

  /// Tool-down orientation (base frame) for picking a screw, turned about
  /// the vertical so the wrist camera's long side lies along the screw.
  /// @p detected's x axis is the screw direction, in @p header's frame.
  /// nullopt if that frame cannot be turned into base.
  std::optional<geometry_msgs::msg::Quaternion> screwAlignedToolDown(
    const std_msgs::msg::Header & header, const geometry_msgs::msg::Pose & detected) const;

  /// When the arm has settled at the observation pose: arrived_at_ + settle_time.
  rclcpp::Time settledAt() const;

  /**
   * @brief True once a detection from an image taken after settledAt() has
   *        been received, so a picture taken while the arm was moving or
   *        still shaking (or before a pick) is never trusted.
   *
   * The detector stamps a message when it sends it, a fraction of a second
   * after taking the picture, so the picture can be slightly older than this.
   */
  bool haveFreshDetections() const;

  /**
   * @brief True if no fresh detection has come detect_timeout s after
   *        settledAt(), i.e. the wrist camera (or detector) has stopped.
   */
  bool detectTimedOut() const;

  /**
   * @brief True if the current state has lasted longer than the number of
   *        seconds in the parameter @p timeout_param.
   */
  bool timedOut(const std::string & timeout_param) const;

  /**
   * @brief RViz only: serves /locate_tray with sim_tray_pose (the overhead
   *        camera), fills the simulated tray and starts publishing simulated
   *        detections (the wrist camera).
   */
  void startSimulation();

  /**
   * @brief RViz only: publishes the simulated tray as wrist camera detections,
   *        on the same topic and in the same format as the real camera.
   */
  void publishSimDetections();

  /**
   * @brief RViz only: stands in for the magnet physically lifting a fastener.
   *
   * Removes one fastener of the target's type from the simulated tray, except
   * on every sim_drop_every_n_picks-th pick, where it leaves it there as if it
   * was dropped.
   */
  void simulatePick();

  State ur5e_state_;
  /// When the current state was entered, for timeouts.
  rclcpp::Time state_entered_;
  /// When the arm last stopped at the observation pose; images from before
  /// settledAt() (this + settle_time) are ignored.
  rclcpp::Time arrived_at_;

  /// Frame the arm is controlled in, and the tray frame from the cameras.
  std::string base_frame_;
  std::string tray_frame_;

  /// Above the tray centre, computed from the tray transform in LOCATING_TRAY.
  geometry_msgs::msg::PoseStamped observe_pose_;
  /// Fastener being picked, chosen in DETECTING.
  Target target_;
  /// Fasteners counted on the tray before the current pick, set in DETECTING.
  int count_before_pick_;
  /// Failed picks in a row, reset once a pick works.
  int failed_picks_;
  /// Where picks could not be planned (base_frame), so DETECTING skips them
  /// instead of choosing the same unreachable part again.
  std::vector<geometry_msgs::msg::Point> skipped_;
  /// Failed actuation goals in a row, reset when a goal succeeds.
  int goal_retries_{0};
  std::string last_goal_error_;   // message of the last failed manipulate goal
  rclcpp::Time goal_sent_at_{0, 0, RCL_ROS_TIME};   // when the current goal was sent
  /// After a failed goal, go home before trying it again: a different arm
  /// configuration usually fixes a failed straight-line move.
  bool recovering_{false};

  // ---- operator control (RViz control panel, /task_manager/command) ----
  using TaskCommand = custom_interfaces::srv::TaskCommand;
  void onCommand(const std::shared_ptr<TaskCommand::Request> req,
                 std::shared_ptr<TaskCommand::Response> res);
  State handleTesting();
  void publishStatus();
  void publishSorted();
  // One line per run event on /task_manager/events (control panel Run stats):
  // "start", "target <type>", "picked <type>", "pick_failed <type>",
  // "skip <type>", "sorted <type>", "retry <what>", "goal_failed <what>",
  // "paused", "resumed", "abort", "done", "error", "ready"
  void event(const std::string & text);
  // The parts camera 1 saw when the task manager read it (DETECTING /
  // VERIFYING, after the arm settled), latched on /task_manager/tray_count:
  // {"hex_screw": n, "hex_bolt": n, "washer": n, "total": n, "when": "DETECTING"},
  // and those detections themselves on /task_manager/tray_pieces (latched, for
  // the RViz parts on the tray: they only change in DETECTING / VERIFYING)
  void publishTrayCount(const std::string & when);
  void publishTrayMesh();

  /**
   * @brief Live tray: the overhead camera re-locates the tray every
   *        live_period s (tray_localiser ~/tray_pose). After LOCATING_TRAY, a
   *        move of more than live_tray_min_move m or live_tray_min_turn_deg
   *        updates the tray frame, so RViz and the collision scene follow the
   *        tray. Smaller changes are camera noise and ignored. The observe pose
   *        is not changed; picks follow the tray through tray_markers.
   */
  void onLiveTray(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr live_tray_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tray_mesh_pub_;
  bool idleForTests() const;
  /// Finish the current fastener, then READY.
  bool stop_requested_{false};
  /// sort_one: back to READY after one successful place.
  bool one_cycle_{false};
  /// locate / observe tests: go READY on entering this state.
  std::optional<State> stop_at_;
  /// TESTING: where to move and what to call it.
  geometry_msgs::msg::PoseStamped test_pose_;
  std::string test_name_;
  /// TESTING: PURE_MOVE (home, bin approach) or MOVE_PLACE (insert into a bin)
  uint8_t test_op_{custom_interfaces::action::Manipulate::Goal::PURE_MOVE};
  double test_retract_{0.0};
  /// Pick + put back test: PLACING puts the part back on the tray
  bool put_back_{false};
  std::map<std::string, int> sorted_;
  rclcpp::Service<TaskCommand>::SharedPtr command_srv_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr sorted_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tray_count_pub_;
  rclcpp::Publisher<Detections>::SharedPtr tray_pieces_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr held_pub_;     // /task_manager/held
  // The part chosen to pick, latched JSON on /task_manager/target (control
  // panel Depth tab, and the detector highlights it in its depth picture):
  // {"seq", "active", "status", "label", "thickness_mm" (null = not
  // measured), "frame", "x", "y" (detections' frame, m), "base": [x, y, z]}.
  // Sent from event(): "target" = active, picked / sorted / skip / ... = not
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr target_pub_;
  int target_seq_{0};
  bool target_active_{false};
  void publishTarget(bool active, const std::string & status);
  std::string targetJson(const Target & t, int seq, bool active, const std::string & status) const;
  // What chooseTarget() would pick from the latest detections while no pick
  // is under way (same JSON, "status": "next"), latched on
  // /task_manager/next_pick, sent when it changes
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr next_pick_pub_;
  std::string next_pick_json_;
  void publishNextPick();
  rclcpp::TimerBase::SharedPtr status_timer_;
  /// Fastener type -> bin TF frame, from /cell/bin_labels (bin ArUco tags,
  /// else cell_layout.yaml). Overrides place_<type>_frame when present.
  std::map<std::string, std::string> bin_for_type_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr bin_labels_sub_;
  /// True once /cell/bin_labels has been received: a type with no bin is
  /// then an error (not the place_<type>_frame fallback).
  bool have_bin_labels_{false};
  /// SCANNING_BINS: set once the arm has reached the scan pose.
  bool scan_moved_{false};
  /// Set by Start: LOCATING_TRAY goes on to SCANNING_BINS.
  bool scan_pending_{false};
  std::optional<geometry_msgs::msg::PoseStamped> scan_pose_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr scan_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture scan_future_;
  /// /set_magnet (gripper_bridge), called directly by ABORT to switch the
  /// magnet off even when no arm goal is running.
  rclcpp::Client<custom_interfaces::srv::SetMagnet>::SharedPtr magnet_client_;
  rclcpp::Time scan_sent_at_{0, 0, RCL_ROS_TIME};
  /// Fastener type -> bin marker id, from /cell/bin_marker_types.
  std::map<std::string, int> marker_of_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr marker_types_sub_;
  /// TF for frames other than base/tray (the bin_<n> frames from scene_visualiser).
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  using LocateTray = custom_interfaces::srv::LocateTray;
  /// Client for the overhead camera's /locate_tray service, and the pending
  /// response while a request is in flight.
  rclcpp::Client<LocateTray>::SharedPtr locate_client_;
  rclcpp::Client<LocateTray>::SharedFuture tray_future_;
  /// Tray pose from the overhead camera as base_frame -> tray_frame. Used to
  /// transform tray-frame poses, and published as a static TF for RViz.
  geometry_msgs::msg::TransformStamped tray_tf_;
  bool tray_located_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tray_tf_broadcaster_;
  /// Wrist camera detections, and the latest message received.
  rclcpp::Subscription<Detections>::SharedPtr detections_sub_;
  Detections::SharedPtr latest_detections_;

  /// Client for the actuation node's "manipulate" action server. runGoal()
  /// uses it to send move/pick/place goals and get their results back.
  rclcpp_action::Client<Manipulate>::SharedPtr actuation_client_;
  /// Set while a sent goal is waiting to be accepted or rejected by the server.
  std::shared_future<GoalHandle::SharedPtr> goal_future_;
  /// Set while an accepted goal is running, waiting for its result.
  std::shared_future<GoalHandle::WrappedResult> result_future_;

  rclcpp::TimerBase::SharedPtr timer_;

  /// Workspace guard: stop flag from webcam 2, when it was last heard from,
  /// and whether the state machine is paused because of it.
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr guard_sub_, guard_active_sub_;
  bool guard_active_{true};   // /workspace_guard/active (switch in the control panel)
  bool guard_seen_{false};
  bool guard_stop_{false};
  rclcpp::Time guard_last_msg_;
  bool paused_{false};
  // Set when the workspace guard stopped a running sort (a person reached in
  // and may have moved the tray or the bin rack). At the next point with
  // nothing on the magnet the task manager goes home, locates the tray and
  // rack again (overhead camera) and re-reads the bin markers, before picking
  // again. Parameter rescan_after_guard (default true)
  bool rescan_after_guard_{false};
  // That rescan with a part on the magnet (the guard stopped it on the way to
  // a bin): home, locate, bin markers - all with the magnet ON - then PLACING
  bool rescan_holding_{false};

  /// RViz only: fakes the overhead camera (/locate_tray) and wrist camera.
  bool use_sim_;
  rclcpp::Service<LocateTray>::SharedPtr sim_locate_server_;
  rclcpp::Publisher<Detections>::SharedPtr sim_detections_pub_;
  rclcpp::TimerBase::SharedPtr sim_timer_;
  std::vector<SimFastener> sim_fasteners_;
  /// RViz only: total MOVE_PICK motions so far, used to decide simulated drops.
  int sim_pick_count_;
};

#endif  // TASK_MANAGER__TASK_MANAGER_HPP_
