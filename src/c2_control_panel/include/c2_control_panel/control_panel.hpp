// RViz control panel for the C2 fastener sorter.
//
//  - Run:     Start / Stop (after this fastener) / ABORT (cancel the move now, magnet off) / Reset
//  - Devices: top-left table, Robot Cam / Overhead Cam / Robot / End Effector connected
//  - Status:  task_manager state, last log line, magnet strength
//  - Counts:  fasteners on the tray (camera 1, as the task manager last read it
//             in DETECTING / VERIFYING: /task_manager/tray_count) and
//             sorted so far (/task_manager/sorted), per type
//  - Cameras: camera 1 (Tony's GUI, annotated JPEG) and the overhead camera
//  - Tests:   magnet, home, observe tray, locate tray + rack, visit a bin, sort one
//  - Bins:    which bin ArUco marker each fastener type follows
//  - Guard:   the workspace guard's picture (debug overlay) and full status
//  - Depth:   what the wrist depth camera sees (height above the tray), the
//             part the task manager chose to pick (or would pick next:
//             nearest the robot) highlighted, and its thickness (washers / nuts)
//  - Detector: Tony's fastener detector running headless (no window):
//             start/stop, camera source, detection switches, tuning, status
//  - Tuning:  task manager settings live (pick heights, magnet, retract), save
//  - Health:  every node the lab launch starts, running / missing / twice
//  - Stats:   this run's parts, failed picks, retries, cycle times, CSV export
//  - Planner: every arm plan (/manipulator/plan_status): time, IK candidates, cost
//  - TF:      tick box for RViz's TF display, button for rqt_tf_tree
//  - Log:     /rosout lines from the C2 nodes
//
// ROS callbacks only store data (under a mutex); a Qt timer updates the widgets.
#pragma once

#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <QImage>
#include <QString>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "custom_interfaces/srv/set_magnet.hpp"
#include "custom_interfaces/srv/task_command.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "rcl_interfaces/msg/log.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

class QLabel;
class QPushButton;
class QSlider;
class QPlainTextEdit;
class QTimer;
class QWidget;
class QLineEdit;
class QComboBox;
class QCheckBox;
class QSpinBox;
class QDoubleSpinBox;

namespace rviz_common {class Display;}

namespace c2_control_panel
{

class ControlPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit ControlPanel(QWidget * parent = nullptr);
  ~ControlPanel() override;
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private Q_SLOTS:
  void refresh();
  void sendCommand(const QString & cmd);
  void setMagnet(double pct);
  void resubscribeCameras();
  void openTfTree();
  void applyBins();

private:
  QWidget * buildRunTab();
  QWidget * buildCameraTab();
  QWidget * buildTestTab();
  QWidget * buildLogTab();
  QWidget * buildBinsTab();
  QWidget * buildDetectorTab();
  QWidget * buildGuardTab();
  void setGuardView(bool on);
  void refreshGuard();
  void guardService(rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client);
  void detectorCommand(int cam, const std::string & cmd);
  void restartCameras();
  void setDetectorParam(const rclcpp::Parameter & p);
  void refreshDetector();

  // Depth tab (depth_tab.cpp)
  QWidget * buildDepthTab();
  void subscribeDepth();
  void setDepthView(bool on);
  void refreshDepth();
  void setDepthParam(const rclcpp::Parameter & p);

  // Tuning / Health / Stats / Planner tabs (extra_tabs.cpp)
  QWidget * buildTuningTab();
  QWidget * buildHealthTab();
  QWidget * buildStatsTab();
  QWidget * buildPlannerTab();
  void subscribeExtras();
  void refreshExtras();
  void refreshTuning();
  void refreshPullback();
  void refreshHealth();
  void refreshStats();
  void refreshPlanner();
  void setTaskParam(const rclcpp::Parameter & p);
  void updateEffective();
  double inUseValue(const std::string & param) const;
  void saveTuning();
  void forgetTuning();
  void showTuningFile();
  void handleEvent(long long ms, const std::string & text);
  void finishPart(long long ms, const std::string & result);
  void clearStats();
  void exportStats();
  void handlePlan(long long ms, const std::string & json);
  void clearPlanner();
  void subscribe();
  void addLog(const std::string & line);
  bool taskIdle() const;
  rviz_common::Display * tfDisplay() const;
  void setTfDisplay(bool on);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<custom_interfaces::srv::TaskCommand>::SharedPtr cmd_client_;
  rclcpp::Client<custom_interfaces::srv::SetMagnet>::SharedPtr magnet_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_, sorted_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr pieces_sub_;   // /task_manager/tray_count
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr magnet_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr log_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr bins_sub_, marker_types_sub_;
  // Workspace guard (/workspace_guard/stop + /workspace_guard/status)
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr guard_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr guard_status_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr guard_reset_client_;
  bool guard_stop_ = true;              // mutex_
  std::string guard_reason_;            // mutex_
  rclcpp::Time guard_time_{0, 0, RCL_STEADY_TIME};   // mutex_
  std::string guard_shown_;             // last state written to the log
  QPushButton * guard_reset_btn_ = nullptr;
  // On/off switch: asks the manipulator (/workspace_guard/enable), shows what
  // it reports (/workspace_guard/active, latched)
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr guard_enable_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr guard_active_sub_;
  int guard_active_ = -1;               // mutex_: -1 unknown (no manipulator), 0 off, 1 on
  QCheckBox * guard_switch_ = nullptr;
  // Guard tab: the guard's picture (debug overlay) and full status
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr guard_img_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr guard_learn_client_;
  rclcpp::AsyncParametersClient::SharedPtr guard_params_;
  QImage guard_image_;                  // mutex_
  bool guard_image_fresh_ = false;      // mutex_
  rclcpp::Time guard_image_time_{0, 0, RCL_STEADY_TIME};    // mutex_
  std::string guard_status_;            // mutex_: last /workspace_guard/status JSON
  rclcpp::Time guard_status_time_{0, 0, RCL_STEADY_TIME};   // mutex_
  int guard_debug_value_ = -1;          // mutex_: debug_overlay read back, -1 = none new
  bool guard_debug_loaded_ = false;
  QLabel * guard_state_ = nullptr;
  QLabel * guard_view_ = nullptr;
  QLabel * guard_img_info_ = nullptr;
  QLabel * guard_details_ = nullptr;
  QCheckBox * guard_debug_ = nullptr;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr set_bins_pub_;
  std::map<std::string, int> bin_of_;   // mutex_: type -> bin index (/cell/bin_labels)
  std::map<std::string, int> marker_of_;  // mutex_: type -> marker id (/cell/bin_marker_types)
  bool bins_fresh_ = false;             // mutex_
  bool bins_loaded_ = false;            // combo boxes show the markers in use
  std::map<std::string, QComboBox *> bin_choice_;
  std::map<std::string, QLabel *> bin_now_;
  QComboBox * visit_bin_ = nullptr;

  // ---- Detector tab: /fastener_detector (headless gui_node), camera 1 + 2 ----
  rclcpp::Client<custom_interfaces::srv::TaskCommand>::SharedPtr det_cmd_client_;
  rclcpp::AsyncParametersClient::SharedPtr det_params_;
  struct DetectorCamera
  {
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub;
    std::string status;                 // mutex_: last ~/status JSON
    rclcpp::Time status_time{0, 0, RCL_STEADY_TIME};   // mutex_
    bool source_loaded = false;         // source box shows the detector's source
    QLabel * state = nullptr;
    QLabel * stats = nullptr;
    QLabel * counts = nullptr;
    QComboBox * source = nullptr;
    std::vector<QWidget *> controls;    // enabled only while the detector answers
  };
  DetectorCamera det_cams_[2];
  // the ROS camera readers' ~/reopen (wrist + overhead video_source)
  std::vector<rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr> reopen_clients_;
  bool det_loaded_ = false;             // settings widgets show the detector's values
  QCheckBox * det_rect_ = nullptr;      // camera 1: only inside the white rectangle
  QCheckBox * det_cam2_parts_ = nullptr;
  QCheckBox * det_cam2_rect_ = nullptr;
  QCheckBox * det_pale_ = nullptr;
  QCheckBox * det_aruco_ = nullptr;
  QSpinBox * det_every_ = nullptr;
  QSpinBox * det_smooth_ = nullptr;
  QDoubleSpinBox * det_score_ = nullptr;
  QComboBox * det_width_ = nullptr;
  std::vector<QWidget *> det_controls_;   // shared settings: enabled while it answers

  /// One camera view: a topic ending in /compressed is read as JPEG/PNG,
  /// anything else as a raw sensor_msgs/Image.
  struct Camera
  {
    QString title;
    QString topic;
    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_sub;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr raw_sub;
    QImage image;               // mutex_
    bool fresh = false;         // mutex_
    rclcpp::Time stamp{0, 0, RCL_STEADY_TIME};   // mutex_
    QLabel * view = nullptr;
    QLabel * info = nullptr;
    QLineEdit * topic_edit = nullptr;
    QComboBox * view_choice = nullptr;   // preset topics for this pane
  };
  Camera cams_[2];
  void subscribeCamera(int i);

  // ---- shared with ROS callbacks (mutex_) ----
  mutable std::mutex mutex_;
  std::string state_ = "no task_manager";
  rclcpp::Time state_time_{0, 0, RCL_ROS_TIME};
  std::map<std::string, int> on_tray_, sorted_;
  bool have_pieces_ = false;
  rclcpp::Time pieces_time_{0, 0, RCL_STEADY_TIME};
  std::string pieces_when_;             // mutex_: DETECTING / VERIFYING
  long long pieces_clock_ms_ = 0;       // mutex_: wall time of that count
  float magnet_ = -1.0F;
  // last message from the robot (/joint_states) and the end effector (/gripper/state)
  rclcpp::Time joint_time_{0, 0, RCL_STEADY_TIME}, magnet_time_{0, 0, RCL_STEADY_TIME};
  std::vector<std::string> new_logs_;
  std::string last_status_;

  // ---- widgets ----
  // device table, top left: Robot Cam, Overhead Cam, Robot, End Effector,
  // Workspace guard
  QLabel * device_labels_[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
  QLabel * state_label_ = nullptr;
  QLabel * status_label_ = nullptr;
  QLabel * magnet_label_ = nullptr;
  std::map<std::string, QLabel *> tray_labels_, sorted_labels_;
  QLabel * tray_total_ = nullptr;
  QLabel * sorted_total_ = nullptr;
  QLabel * pieces_age_ = nullptr;
  QSlider * magnet_slider_ = nullptr;
  QLabel * magnet_slider_value_ = nullptr;
  QPlainTextEdit * log_ = nullptr;
  std::vector<QPushButton *> test_buttons_;
  QPushButton * start_btn_ = nullptr;
  QPushButton * stop_btn_ = nullptr;
  QTimer * timer_ = nullptr;
  QCheckBox * tf_check_ = nullptr;

  // ---- Tuning tab: /task_manager parameters, set live ----
  rclcpp::AsyncParametersClient::SharedPtr tm_params_;
  struct TuneBox
  {
    std::string param;
    double scale = 1.0;         // widget units per parameter unit (1000: m -> mm)
    bool is_int = false;
    bool unset_below_zero = false;   // widget minimum (-1) = parameter -1 ("not set")
    QDoubleSpinBox * box = nullptr;
  };
  std::vector<TuneBox> tune_boxes_;
  std::map<std::string, double> tune_values_;   // mutex_: read back from the task manager
  bool tune_values_new_ = false;   // mutex_
  bool tune_requested_ = false;
  bool tune_loaded_ = false;       // boxes show the task manager's values
  QLabel * tune_state_ = nullptr;
  // place_pullback lives in /scene_visualiser (it makes the bin_N_place frames)
  rclcpp::AsyncParametersClient::SharedPtr sv_params_;
  QDoubleSpinBox * pullback_box_ = nullptr;
  QLabel * pullback_state_ = nullptr;
  double pullback_value_ = 0.0;     // mutex_
  bool pullback_new_ = false;       // mutex_
  bool pullback_requested_ = false;
  bool pullback_loaded_ = false;
  QLabel * tune_file_ = nullptr;
  std::map<std::string, QLabel *> tune_effective_;
  std::vector<QWidget *> tune_controls_;

  // ---- Depth tab: /fastener_detector/depth_image (live, and latched as it
  // was when the part was chosen), /task_manager/target, ~/thickness ----
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr depth_live_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr depth_chosen_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr pick_target_sub_, thickness_sub_,
    next_pick_sub_;
  QImage depth_live_, depth_chosen_;     // mutex_
  bool depth_live_fresh_ = false;        // mutex_
  bool depth_chosen_fresh_ = false;      // mutex_
  rclcpp::Time depth_live_time_{0, 0, RCL_STEADY_TIME};     // mutex_
  rclcpp::Time depth_chosen_time_{0, 0, RCL_STEADY_TIME};   // mutex_
  std::string pick_target_;              // mutex_: last /task_manager/target JSON
  std::string next_pick_;                // mutex_: last /task_manager/next_pick JSON
  std::string thickness_status_;         // mutex_: last /fastener_detector/thickness JSON
  rclcpp::Time thickness_time_{0, 0, RCL_STEADY_TIME};      // mutex_
  bool depth_tab_open_ = false;
  bool depth_show_chosen_ = false;       // showing the picture at the choice
  QLabel * depth_pick_ = nullptr;        // banner: chosen part + thickness
  QLabel * depth_view_ = nullptr;
  QLabel * depth_info_ = nullptr;
  QLabel * depth_source_ = nullptr;
  QComboBox * depth_show_ = nullptr;     // Live / When the part was chosen
  QComboBox * depth_mode_ = nullptr;     // height above tray / distance
  QDoubleSpinBox * depth_max_ = nullptr;
  // depth smoothing on the wrist stream (detector depth_* parameters, which
  // it passes on to webcam_http_server.py /filters)
  QCheckBox * depth_spatial_ = nullptr;
  QCheckBox * depth_temporal_ = nullptr;
  QSpinBox * depth_delta_ = nullptr;
  QSpinBox * depth_passes_ = nullptr;
  std::vector<QWidget *> depth_filter_controls_;
  std::map<std::string, double> depth_filter_values_;   // mutex_: read back
  bool depth_filter_new_ = false;        // mutex_
  bool depth_filter_requested_ = false;
  bool depth_filter_loaded_ = false;
  void refreshDepthFilters();

  // ---- Health tab ----
  QLabel * health_table_ = nullptr;
  // /controller_watch/status: which UR trajectory controller is active
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr ctrl_watch_sub_;
  std::string ctrl_watch_;              // mutex_
  rclcpp::Time ctrl_watch_time_{0, 0, RCL_STEADY_TIME};   // mutex_
  QLabel * health_time_ = nullptr;
  int health_tick_ = 0;

  // ---- Stats tab: /task_manager/events ----
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr events_sub_;
  std::vector<std::pair<long long, std::string>> new_events_;   // mutex_: (ms since epoch, text)
  struct PartRecord
  {
    int n = 0;
    std::string type, result;
    long long started = 0, finished = 0;
    int failed_picks = 0, retries = 0;
  };
  std::vector<PartRecord> parts_;
  PartRecord part_;
  bool in_part_ = false;
  std::map<std::string, int> stat_failed_, stat_skipped_;
  int stat_retries_ = 0, stat_goal_failed_ = 0, stat_pauses_ = 0, stat_errors_ = 0,
    stat_aborts_ = 0;
  long long run_start_ = 0, run_end_ = 0;
  QLabel * stats_run_ = nullptr;
  QLabel * stats_table_ = nullptr;
  QLabel * stats_totals_ = nullptr;
  QPlainTextEdit * stats_log_ = nullptr;

  // ---- Planner tab: /manipulator/plan_status ----
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr plan_sub_;
  std::vector<std::pair<long long, std::string>> new_plans_;   // mutex_
  int plan_pose_ = 0, plan_pose_failed_ = 0, plan_line_ = 0, plan_line_failed_ = 0;
  int plan_compared_ = 0, plan_compare_planned_ = 0, plan_compare_chosen_ = 0,
    plan_relaxed_ = 0;
  double plan_time_sum_ = 0.0, plan_time_max_ = 0.0;
  long long plan_last_ms_ = 0;
  std::string plan_last_;
  QLabel * plan_last_label_ = nullptr;
  QLabel * plan_totals_ = nullptr;
  QPlainTextEdit * plan_log_ = nullptr;
  // Planner lines + task manager events, appended to <workspace>/logs/planner.txt
  std::ofstream plan_file_;
  QString plan_file_path_;
  QLabel * plan_file_label_ = nullptr;
  void openPlanFile();
  void writePlanFile(const std::string & line);
};

}  // namespace c2_control_panel
