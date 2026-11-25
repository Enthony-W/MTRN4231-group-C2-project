// RViz control panel for the C2 fastener sorter.
//
//  - Run:     Start / Stop (after this fastener) / ABORT (cancel the move now, magnet off) / Reset
//  - Devices: top-left table, Robot Cam / Overhead Cam / Robot / End Effector connected
//  - Status:  task_manager state, last log line, magnet strength
//  - Counts:  fasteners on the tray (camera 1, /fastener_detector/pieces) and
//             sorted so far (/task_manager/sorted), per type
//  - Cameras: camera 1 (Tony's GUI, annotated JPEG) and the overhead camera
//  - Tests:   magnet, home, observe tray, locate tray + rack, visit a bin, sort one
//  - Bins:    which bin ArUco marker each fastener type follows
//  - Detector: Tony's fastener detector running headless (no window):
//             start/stop, camera source, detection switches, tuning, status
//  - TF:      tick box for RViz's TF display, button for rqt_tf_tree
//  - Log:     /rosout lines from the C2 nodes
//
// ROS callbacks only store data (under a mutex); a Qt timer updates the widgets.
#pragma once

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
  void detectorCommand(int cam, const std::string & cmd);
  void restartCameras();
  void setDetectorParam(const rclcpp::Parameter & p);
  void refreshDetector();
  void subscribe();
  void addLog(const std::string & line);
  bool taskIdle() const;
  rviz_common::Display * tfDisplay() const;
  void setTfDisplay(bool on);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<custom_interfaces::srv::TaskCommand>::SharedPtr cmd_client_;
  rclcpp::Client<custom_interfaces::srv::SetMagnet>::SharedPtr magnet_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_, sorted_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr pieces_sub_;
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
};

}  // namespace c2_control_panel
