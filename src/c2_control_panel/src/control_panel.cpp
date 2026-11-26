#include "c2_control_panel/control_panel.hpp"

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <fstream>

#include <signal.h>
#include <sys/types.h>
#include <regex>

#include <set>

#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFont>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QTabWidget>
#include <QTimer>
#include <QVBoxLayout>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display.hpp"
#include "rviz_common/display_group.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"

namespace c2_control_panel
{

namespace
{
const char * const TYPES[] = {"hex_screw", "hex_bolt", "washer"};
const char * const TYPE_NAMES[] = {"Screws (hex_screw)", "Bolts (hex_bolt)", "Washers"};
// The bins' ArUco markers (DICT_4X4_50, one per bin)
constexpr int kFirstBinMarker = 20;
constexpr int kLastBinMarker = 28;
// Nodes whose log lines are shown in the Log tab
const char * const LOG_NODES[] = {"task_manager", "manipulator", "gripper_bridge",
  "tray_localiser", "scene_visualiser", "fastener_detector", "bin_tag_detector",
  "workspace_guard", "controller_watch"};

// Preset views for the two camera panes (the topic box still takes any topic)
struct CameraPreset {const char * name; const char * topic;};
// "Depth": the wrist RealSense depth coloured near = red .. far = blue, with
// the detector's last washer / hex bolt thickness checks (fastener_detector)
const CameraPreset CAMERA_PRESETS[2][4] = {
  {{"Camera 1 - pieces", "/fastener_detector/annotated_image/compressed"},
   {"Wrist - bin markers", "/bin_tag_detector/annotated_image"},
   {"Wrist - depth (RealSense)", "/fastener_detector/depth_image/compressed"},
   {"Detector camera 2", "/fastener_detector/cam2/annotated_image/compressed"}},
  {{"Overhead - tray + rack", "/overhead_camera/image_raw"},
   {"Workspace guard", "/workspace_guard/annotated_image/compressed"},
   {"Wrist - depth (RealSense)", "/fastener_detector/depth_image/compressed"},
   {"Detector camera 2", "/fastener_detector/cam2/annotated_image/compressed"}},
};

// index = row * 3 + col; row 0 = top; col 0 = the hex_screw end, which is on
// the RIGHT when you stand at the robot facing the bins
QString binName(int i)
{
  static const char * rows[] = {"top", "middle", "bottom"};
  static const char * cols[] = {"right", "centre", "left"};
  return QString("Bin %1 - %2 %3").arg(i).arg(rows[i / 3]).arg(cols[i % 3]);
}

QPushButton * button(const QString & text, const QString & tip, const QString & style = "")
{
  auto * b = new QPushButton(text);
  b->setToolTip(tip);
  b->setMinimumHeight(30);
  if (!style.isEmpty()) {b->setStyleSheet(style);}
  return b;
}

// One value from a flat-ish JSON string (the detector's status): the text of
// a "string", or the raw number / true / false / null; "" if the key is missing
std::string jsonValue(const std::string & json, const std::string & key)
{
  const std::regex re("\"" + key + "\"\\s*:\\s*(?:\"([^\"]*)\"|([^,}\\s]+))");
  std::smatch m;
  if (!std::regex_search(json, m, re)) {return "";}
  return m[1].matched ? m[1].str() : m[2].str();
}

double jsonNumber(const std::string & json, const std::string & key, double fallback = 0.0)
{
  const std::string v = jsonValue(json, key);
  try {
    return v.empty() || v == "null" ? fallback : std::stod(v);
  } catch (const std::exception &) {
    return fallback;
  }
}

// Detector sources offered in the Detector tab (the box takes any other
// camera:... or a video file path too)
const char * const DETECTOR_SOURCES[] = {
  "camera:http://localhost:8082/video",   // wrist RealSense, Windows stream
  "camera:http://localhost:8081/video",   // overhead camera, Windows stream
  "camera:0",
};

QImage toQImage(const sensor_msgs::msg::Image & m)
{
  const auto * d = m.data.data();
  const int w = static_cast<int>(m.width), h = static_cast<int>(m.height);
  const int step = static_cast<int>(m.step);
  if (m.encoding == "rgb8") {
    return QImage(d, w, h, step, QImage::Format_RGB888).copy();
  }
  if (m.encoding == "bgr8") {
    return QImage(d, w, h, step, QImage::Format_RGB888).rgbSwapped();
  }
  if (m.encoding == "mono8") {
    return QImage(d, w, h, step, QImage::Format_Grayscale8).copy();
  }
  if (m.encoding == "rgba8") {
    return QImage(d, w, h, step, QImage::Format_RGBA8888).copy();
  }
  if (m.encoding == "bgra8") {
    return QImage(d, w, h, step, QImage::Format_ARGB32).copy();
  }
  return QImage();
}
}  // namespace

ControlPanel::ControlPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  cams_[0].title = "Wrist camera (camera 1)";
  cams_[0].topic = "/fastener_detector/annotated_image/compressed";
  cams_[1].title = "Overhead camera (camera 2)";
  cams_[1].topic = "/overhead_camera/image_raw";

  // Everything in a scroll area, so the panel (and the RViz window) can be
  // made smaller than its contents: it scrolls instead of forcing the size
  auto * outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  auto * scroll_all = new QScrollArea();
  scroll_all->setWidgetResizable(true);
  scroll_all->setFrameShape(QFrame::NoFrame);
  auto * content = new QWidget();
  scroll_all->setWidget(content);
  outer->addWidget(scroll_all);
  auto * layout = new QVBoxLayout(content);
  layout->setContentsMargins(4, 4, 4, 4);

  // ---- state + main buttons, always visible ----
  state_label_ = new QLabel("waiting for task_manager...");
  QFont f = state_label_->font();
  f.setPointSize(f.pointSize() + 4);
  f.setBold(true);
  state_label_->setFont(f);
  state_label_->setAlignment(Qt::AlignCenter);
  state_label_->setStyleSheet("padding:6px; border-radius:4px; background:#ddd;");

  status_label_ = new QLabel("");
  status_label_->setWordWrap(true);
  status_label_->setStyleSheet("color:#333;");

  // ---- top row: device table (left), state + status (right) ----
  auto * top = new QHBoxLayout();
  auto * devices = new QGridLayout();
  devices->setHorizontalSpacing(6);
  devices->setVerticalSpacing(1);
  const char * device_names[5] = {"Robot Cam", "Overhead Cam", "Robot", "End Effector",
    "Workspace guard"};
  for (int i = 0; i < 5; ++i) {
    devices->addWidget(new QLabel(device_names[i]), i, 0);
    device_labels_[i] = new QLabel("-");
    device_labels_[i]->setAlignment(Qt::AlignCenter);
    device_labels_[i]->setMinimumWidth(90);
    devices->addWidget(device_labels_[i], i, 1);
  }
  // The guard latches after an arm was in the work area: Reset clears it
  // (keep the area clear: it relearns the background)
  guard_reset_btn_ = new QPushButton("Reset");
  guard_reset_btn_->setToolTip(
    "Workspace guard: clear a latched stop and relearn the empty work area");
  guard_reset_btn_->setMaximumHeight(20);
  connect(guard_reset_btn_, &QPushButton::clicked, this, [this]() {
      if (!guard_reset_client_ || !guard_reset_client_->service_is_ready()) {
        addLog("panel: workspace guard not running");
        return;
      }
      guard_reset_client_->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>(),
        [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
          const auto r = fut.get();
          addLog(std::string("panel: guard reset -> ") + (r->success ? "" : "FAILED: ") +
          r->message);
        });
    });
  devices->addWidget(guard_reset_btn_, 4, 2);
  guard_switch_ = new QCheckBox("On");
  guard_switch_->setEnabled(false);   // until the manipulator reports its state
  guard_switch_->setToolTip(
    "Workspace guard on/off (in the manipulator). Off: the arm ignores the guard\n"
    "and moves even with a person in the work area. Starts as set at launch\n"
    "(lab.launch.py workspace_guard:=true/false)");
  connect(guard_switch_, &QCheckBox::clicked, this, [this](bool on) {
      if (!on) {
        const auto answer = QMessageBox::warning(
          this, "Workspace guard off?",
          "With the guard off the arm moves even when a person is in the work area.\n"
          "Use the pendant / e-stop to stop it.\n\nSwitch the guard off?",
          QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
        if (answer != QMessageBox::Yes) {
          guard_switch_->setChecked(true);
          return;
        }
      }
      std_msgs::msg::Bool m;
      m.data = on;
      guard_enable_pub_->publish(m);
      addLog(std::string("panel: workspace guard -> switch ") + (on ? "ON" : "OFF"));
    });
  devices->addWidget(guard_switch_, 4, 3);
  auto * device_box = new QWidget();
  device_box->setLayout(devices);
  device_box->setToolTip(
    "Connected = a message in the last 3 s.\n"
    "Robot Cam: camera 1 image, Overhead Cam: overhead image,\n"
    "Robot: /joint_states, End Effector: /gripper/state (Arduino heartbeat)\n"
    "Workspace guard: Clear / STOP (arm in the work area, table markers not seen...)"
    " / Not running. While it says STOP the real arm will not move");
  top->addWidget(device_box, 0, Qt::AlignTop | Qt::AlignLeft);
  auto * state_col = new QVBoxLayout();
  state_col->addWidget(state_label_);
  state_col->addWidget(status_label_);
  state_col->addStretch(1);
  top->addLayout(state_col, 1);
  layout->addLayout(top);

  auto * run = new QHBoxLayout();
  start_btn_ = button("Start", "Sort the whole tray",
      "background:#2e7d32; color:white; font-weight:bold;");
  stop_btn_ = button("Stop", "Finish the fastener in hand, then wait");
  auto * abort_btn = button("ABORT",
      "Cancel the arm's move now and switch the magnet off (a held part drops). "
      "The hardware E-stop is still the real stop",
      "background:#c62828; color:white; font-weight:bold;");
  auto * reset_btn = button("Reset", "Clear ERROR / DONE so tests or Start can run");
  run->addWidget(start_btn_);
  run->addWidget(stop_btn_);
  run->addWidget(abort_btn);
  run->addWidget(reset_btn);
  layout->addLayout(run);
  connect(start_btn_, &QPushButton::clicked, this, [this]() {sendCommand("start");});
  connect(stop_btn_, &QPushButton::clicked, this, [this]() {sendCommand("stop");});
  connect(abort_btn, &QPushButton::clicked, this, [this]() {
      sendCommand("abort");
      setMagnet(0.0);   // also straight to the gripper, in case the task manager is down
    });
  connect(reset_btn, &QPushButton::clicked, this, [this]() {sendCommand("reset");});

  // Counts always visible; cameras / tests / log in tabs (cameras first)
  layout->addWidget(buildRunTab());
  auto * tabs = new QTabWidget();
  tabs->addTab(buildCameraTab(), "Cameras");
  tabs->addTab(buildTestTab(), "Test parts");
  tabs->addTab(buildBinsTab(), "Bins");
  tabs->addTab(buildTuningTab(), "Tuning");
  tabs->addTab(buildDetectorTab(), "Detector");
  auto * depth_tab = buildDepthTab();
  tabs->addTab(depth_tab, "Depth");
  auto * guard_tab = buildGuardTab();
  tabs->addTab(guard_tab, "Guard");
  connect(tabs, &QTabWidget::currentChanged, this, [this, tabs, guard_tab, depth_tab](int) {
      setGuardView(tabs->currentWidget() == guard_tab);
      setDepthView(tabs->currentWidget() == depth_tab);
    });
  tabs->addTab(buildHealthTab(), "Health");
  tabs->addTab(buildStatsTab(), "Stats");
  tabs->addTab(buildPlannerTab(), "Planner");
  tabs->addTab(buildLogTab(), "Log");
  layout->addWidget(tabs, 1);
  setMinimumWidth(320);

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &ControlPanel::refresh);
}

ControlPanel::~ControlPanel() = default;

QWidget * ControlPanel::buildRunTab()
{
  auto * w = new QWidget();
  auto * v = new QVBoxLayout(w);
  v->setContentsMargins(0, 0, 0, 0);
  auto * box = new QGroupBox("Fasteners");
  auto * g = new QGridLayout(box);
  auto * h1 = new QLabel("<b>On tray</b>");
  auto * h2 = new QLabel("<b>Sorted</b>");
  h1->setAlignment(Qt::AlignCenter);
  h2->setAlignment(Qt::AlignCenter);
  g->addWidget(h1, 0, 1);
  g->addWidget(h2, 0, 2);
  QFont big;
  big.setPointSize(big.pointSize() + 3);
  big.setBold(true);
  int row = 1;
  for (int i = 0; i < 3; ++i, ++row) {
    g->addWidget(new QLabel(TYPE_NAMES[i]), row, 0);
    auto * a = new QLabel("-");
    auto * b = new QLabel("0");
    a->setFont(big);
    b->setFont(big);
    a->setAlignment(Qt::AlignCenter);
    b->setAlignment(Qt::AlignCenter);
    g->addWidget(a, row, 1);
    g->addWidget(b, row, 2);
    tray_labels_[TYPES[i]] = a;
    sorted_labels_[TYPES[i]] = b;
  }
  g->addWidget(new QLabel("<b>Total</b>"), row, 0);
  tray_total_ = new QLabel("-");
  sorted_total_ = new QLabel("0");
  tray_total_->setFont(big);
  sorted_total_->setFont(big);
  tray_total_->setAlignment(Qt::AlignCenter);
  sorted_total_->setAlignment(Qt::AlignCenter);
  g->addWidget(tray_total_, row, 1);
  g->addWidget(sorted_total_, row, 2);
  v->addWidget(box);

  auto * row2 = new QHBoxLayout();
  magnet_label_ = new QLabel("Magnet: -");
  magnet_label_->setFont(big);
  row2->addWidget(magnet_label_, 1);
  auto * reset_counts = button("Reset sorted", "Zero the 'Sorted' column");
  connect(reset_counts, &QPushButton::clicked, this, [this]() {sendCommand("reset_counts");});
  row2->addWidget(reset_counts);
  v->addLayout(row2);

  // TF: frames in the 3D view (RViz's TF display), and the frame tree in its own window
  auto * row3 = new QHBoxLayout();
  tf_check_ = new QCheckBox("Show TF frames");
  tf_check_->setToolTip("Turns on RViz's TF display (axes + names of every frame)");
  connect(tf_check_, &QCheckBox::toggled, this, [this](bool on) {setTfDisplay(on);});
  row3->addWidget(tf_check_);
  row3->addStretch(1);
  auto * tf_tree = button("TF tree window", "Opens rqt_tf_tree: which frame is attached to which");
  connect(tf_tree, &QPushButton::clicked, this, &ControlPanel::openTfTree);
  row3->addWidget(tf_tree);
  v->addLayout(row3);
  pieces_age_ = new QLabel("camera 1: no pieces message yet");
  pieces_age_->setStyleSheet("color:#666;");
  v->addWidget(pieces_age_);
  return w;
}

QWidget * ControlPanel::buildCameraTab()
{
  auto * w = new QWidget();
  auto * v = new QVBoxLayout(w);
  for (int i = 0; i < 2; ++i) {
    auto & c = cams_[i];
    auto * box = new QGroupBox(c.title);
    auto * bv = new QVBoxLayout(box);
    c.view = new QLabel("no image yet");
    c.view->setAlignment(Qt::AlignCenter);
    c.view->setMinimumSize(200, 120);
    c.view->setStyleSheet("background:#222; color:#aaa;");
    c.view->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    bv->addWidget(c.view, 1);
    auto * row = new QHBoxLayout();
    c.view_choice = new QComboBox();
    for (const auto & p : CAMERA_PRESETS[i]) {c.view_choice->addItem(p.name, p.topic);}
    c.view_choice->addItem("Other (type a topic)", "");
    const int known = c.view_choice->findData(c.topic);
    c.view_choice->setCurrentIndex(known >= 0 ? known : c.view_choice->count() - 1);
    connect(
      c.view_choice, QOverload<int>::of(&QComboBox::activated), this, [this, i](int idx) {
        const QString t = cams_[i].view_choice->itemData(idx).toString();
        if (t.isEmpty()) {cams_[i].topic_edit->setFocus(); return;}
        cams_[i].topic_edit->setText(t);
        resubscribeCameras();
      });
    row->addWidget(c.view_choice);
    c.topic_edit = new QLineEdit(c.topic);
    c.topic_edit->setToolTip("Image topic (ending in /compressed = JPEG). Enter to apply");
    connect(c.topic_edit, &QLineEdit::returnPressed, this, &ControlPanel::resubscribeCameras);
    row->addWidget(c.topic_edit, 1);
    c.info = new QLabel("");
    c.info->setStyleSheet("color:#666;");
    row->addWidget(c.info);
    bv->addLayout(row);
    v->addWidget(box, 1);
  }
  return w;
}

QWidget * ControlPanel::buildTestTab()
{
  auto * w = new QWidget();
  auto * v = new QVBoxLayout(w);
  auto * note = new QLabel(
    "Each test runs on its own. Only available when the task is READY, DONE or ERROR "
    "(press Stop / Reset first). Keep a hand on the E-stop.");
  note->setWordWrap(true);
  note->setStyleSheet("color:#555;");
  v->addWidget(note);

  // Gripper
  auto * g1 = new QGroupBox("1. Electromagnet (gripper_bridge -> Arduino)");
  auto * l1 = new QVBoxLayout(g1);
  auto * r1 = new QHBoxLayout();
  magnet_slider_ = new QSlider(Qt::Horizontal);
  magnet_slider_->setRange(0, 100);
  magnet_slider_->setValue(50);
  magnet_slider_value_ = new QLabel("50%");
  connect(magnet_slider_, &QSlider::valueChanged, this,
    [this](int val) {magnet_slider_value_->setText(QString::number(val) + "%");});
  r1->addWidget(magnet_slider_, 1);
  r1->addWidget(magnet_slider_value_);
  l1->addLayout(r1);
  auto * r1b = new QHBoxLayout();
  auto * set = button("Set", "Magnet to the slider value");
  auto * on = button("On 100%", "Magnet fully on");
  auto * off = button("Off", "Magnet off", "font-weight:bold;");
  connect(set, &QPushButton::clicked, this, [this]() {setMagnet(magnet_slider_->value());});
  connect(on, &QPushButton::clicked, this, [this]() {setMagnet(100.0);});
  connect(off, &QPushButton::clicked, this, [this]() {setMagnet(0.0);});
  r1b->addWidget(set);
  r1b->addWidget(on);
  r1b->addWidget(off);
  l1->addLayout(r1b);
  v->addWidget(g1);
  test_buttons_.insert(test_buttons_.end(), {set, on});   // Off is always allowed

  // Cameras / localisation
  auto * g2 = new QGroupBox("2. Cameras: overhead (tray + rack), wrist (bin markers)");
  auto * l2 = new QVBoxLayout(g2);
  auto * loc = button("Locate tray + rack",
      "One overhead photo -> tray pose, tray_markers frame and rack pose (no arm motion)");
  connect(loc, &QPushButton::clicked, this, [this]() {sendCommand("locate");});
  l2->addWidget(loc);
  auto * scan = button("Scan bins",
      "Locate, move the wrist camera to the bin scan pose and read the bins' markers "
      "(result: Bins tab; picture: Cameras tab, 'Wrist - bin markers'). No sorting");
  connect(scan, &QPushButton::clicked, this, [this]() {sendCommand("scan_bins");});
  l2->addWidget(scan);
  v->addWidget(g2);
  test_buttons_.insert(test_buttons_.end(), {loc, scan});

  // Arm
  auto * g3 = new QGroupBox("3. Arm motion (MoveIt)");
  auto * l3 = new QGridLayout(g3);
  auto * home = button("Home", "Move to the home pose");
  auto * observe = button("Above tray", "Move to the camera pose above the tray (locates it first)");
  connect(home, &QPushButton::clicked, this, [this]() {sendCommand("home");});
  connect(observe, &QPushButton::clicked, this, [this]() {sendCommand("observe");});
  l3->addWidget(home, 0, 0);
  l3->addWidget(observe, 0, 1);
  visit_bin_ = new QComboBox();
  for (int i = 0; i < 9; ++i) {visit_bin_->addItem(binName(i));}
  auto * visit = button("Go to bin approach", "Move to the pose just outside this bin's slot "
      "(where the angled place starts), magnet off");
  connect(visit, &QPushButton::clicked, this,
    [this]() {sendCommand(QString("bin:%1").arg(visit_bin_->currentIndex()));});
  auto * insert = button("Insert into bin", "Full place move into this bin's slot and "
      "straight back out, magnet off (checks the slot clearance)");
  connect(insert, &QPushButton::clicked, this,
    [this]() {sendCommand(QString("insert:%1").arg(visit_bin_->currentIndex()));});
  l3->addWidget(visit_bin_, 1, 0);
  l3->addWidget(visit, 1, 1);
  l3->addWidget(insert, 2, 1);
  test_buttons_.insert(test_buttons_.end(), {visit, insert});
  v->addWidget(g3);
  test_buttons_.insert(test_buttons_.end(), {home, observe});

  // Sorting
  auto * g4 = new QGroupBox("4. Pick and place");
  auto * l4 = new QVBoxLayout(g4);
  auto * one = button("Sort ONE fastener",
      "Locate, look, pick the best piece, check it left the tray, drop it in its bin, stop");
  connect(one, &QPushButton::clicked, this, [this]() {sendCommand("sort_one");});
  auto * put_back = button("Pick + put back",
      "Locate, look, pick the best piece, check it left the tray, then put it back "
      "where it was (no bins)");
  connect(put_back, &QPushButton::clicked, this, [this]() {sendCommand("pick_return");});
  l4->addWidget(put_back);
  l4->addWidget(one);
  v->addWidget(g4);
  test_buttons_.insert(test_buttons_.end(), {put_back, one});

  v->addStretch(1);
  auto * scroll = new QScrollArea();
  scroll->setWidget(w);
  scroll->setWidgetResizable(true);
  return scroll;
}

QWidget * ControlPanel::buildBinsTab()
{
  auto * w = new QWidget();
  auto * v = new QVBoxLayout(w);
  auto * note = new QLabel(
    "Each bin carries an ArUco marker card (ids 20-28) hooked into its slot. Pick "
    "the marker each type goes to: the parts follow that bin wherever it sits "
    "in the rack. Start reads the markers first (wrist camera, bin scan pose) "
    "and stops with an error if a type's marker is not seen. Apply saves the "
    "choice (~/.ros/c2_bin_markers.yaml). Print: CameraPerception/markers/"
    "bin_markers_ids_20-28_25mm.pdf.");
  note->setWordWrap(true);
  note->setStyleSheet("color:#555;");
  v->addWidget(note);
  auto * box = new QGroupBox("Marker for each type");
  auto * g = new QGridLayout(box);
  g->addWidget(new QLabel("<b>Type</b>"), 0, 0);
  g->addWidget(new QLabel("<b>Marker</b>"), 0, 1);
  g->addWidget(new QLabel("<b>Bin (last scan)</b>"), 0, 2);
  for (int i = 0; i < 3; ++i) {
    g->addWidget(new QLabel(TYPE_NAMES[i]), i + 1, 0);
    auto * c = new QComboBox();
    for (int id = kFirstBinMarker; id <= kLastBinMarker; ++id) {
      c->addItem(QString("Marker %1").arg(id), id);
    }
    g->addWidget(c, i + 1, 1);
    auto * now = new QLabel("-");
    g->addWidget(now, i + 1, 2);
    bin_choice_[TYPES[i]] = c;
    bin_now_[TYPES[i]] = now;
  }
  v->addWidget(box);
  auto * row = new QHBoxLayout();
  auto * apply = button("Apply", "Use (and save) these markers", "font-weight:bold;");
  auto * revert = button("Show current", "Set the boxes back to the markers in use");
  connect(apply, &QPushButton::clicked, this, &ControlPanel::applyBins);
  connect(revert, &QPushButton::clicked, this, [this]() {bins_loaded_ = false;});
  row->addWidget(apply);
  row->addWidget(revert);
  v->addLayout(row);
  v->addStretch(1);
  return w;
}

QWidget * ControlPanel::buildDetectorTab()
{
  auto * w = new QWidget();
  auto * v = new QVBoxLayout(w);
  auto * note = new QLabel(
    "Tony's fastener detector runs in the background, no window. Camera 1 (wrist) "
    "finds the screws, bolts and washers on the tray and publishes "
    "/fastener_detector/pieces for the task manager; camera 2 can run at the same "
    "time (as his '2nd webcam'). Pictures: Cameras tab ('Camera 1 - pieces', "
    "'Detector camera 2'). Settings change live and last until the detector "
    "restarts (defaults: CameraPerception/config/detector_params.yaml). Tony's "
    "window instead: lab.launch.py detector_gui:=true.");
  note->setWordWrap(true);
  note->setStyleSheet("color:#555;");
  v->addWidget(note);

  auto * restart = button("Restart cameras",
      "After a camera was unplugged / plugged back in, or a picture froze:\n"
      "restarts the Windows camera streams (overhead :8081, wrist :8082; the stream\n"
      "watcher lab.launch.py starts), then reopens the wrist + overhead camera\n"
      "readers and the detector's cameras. Takes ~10-30 s; the arm should be still",
      "font-weight:bold;");
  connect(restart, &QPushButton::clicked, this, &ControlPanel::restartCameras);
  v->addWidget(restart);

  // ---- one box per camera: status, source, start / stop ----
  for (int i = 0; i < 2; ++i) {
    auto & c = det_cams_[i];
    auto * box = new QGroupBox(i == 0 ? "Camera 1 - parts on the tray (wrist)" :
      "Camera 2 - at the same time (optional)");
    auto * bl = new QVBoxLayout(box);
    c.state = new QLabel("no detector");
    QFont f = c.state->font();
    f.setBold(true);
    c.state->setFont(f);
    c.state->setWordWrap(true);
    c.stats = new QLabel("-");
    c.stats->setWordWrap(true);
    c.counts = new QLabel("-");
    bl->addWidget(c.state);
    bl->addWidget(c.stats);
    bl->addWidget(c.counts);
    c.source = new QComboBox();
    c.source->setEditable(true);
    // camera 1 normally the wrist stream, camera 2 the overhead stream
    c.source->addItem(DETECTOR_SOURCES[i]);
    for (const char * s : DETECTOR_SOURCES) {
      if (c.source->findText(s) < 0) {c.source->addItem(s);}
    }
    c.source->setToolTip(
      "camera:http://localhost:8082/video = wrist RealSense (Windows stream)\n"
      "camera:http://localhost:8081/video = overhead camera (Windows stream)\n"
      "camera:0 / camera:/dev/video2 = a USB camera on this PC (one camera each)\n"
      "or the path of a video file (it loops)");
    bl->addWidget(c.source);
    auto * row = new QHBoxLayout();
    auto * browse = button("Video file...", "Pick a video file for this camera");
    auto * start = button("Start", "Start detecting on the camera / video above (restarts it)",
        "font-weight:bold;");
    auto * stop = button("Stop", i == 0 ?
        "Stop camera 1 (no more /fastener_detector/pieces: the task manager waits)" :
        "Stop camera 2");
    connect(browse, &QPushButton::clicked, this, [this, i]() {
        const QString f = QFileDialog::getOpenFileName(
          this, QString("Video for detector camera %1").arg(i + 1), QString(),
          "Video files (*.mp4 *.avi *.mov *.mkv *.webm *.m4v);;All files (*)");
        if (!f.isEmpty()) {det_cams_[i].source->setEditText(f);}
      });
    connect(start, &QPushButton::clicked, this, [this, i]() {
        const std::string src = det_cams_[i].source->currentText().trimmed().toStdString();
        detectorCommand(i, src.empty() ? "start" : "source:" + src);
      });
    connect(stop, &QPushButton::clicked, this, [this, i]() {detectorCommand(i, "stop");});
    row->addWidget(browse);
    row->addWidget(start);
    row->addWidget(stop);
    bl->addLayout(row);
    c.controls = {c.source, browse, start, stop};
    v->addWidget(box);
  }

  // ---- detection switches ----
  auto * sw_box = new QGroupBox("Detection");
  auto * swl = new QVBoxLayout(sw_box);
  det_rect_ = new QCheckBox("Camera 1: only inside the white rectangle");
  det_rect_->setToolTip(
    "Finds the white sheet and only looks for parts inside it.\n"
    "No rectangle in view = no parts counted");
  det_cam2_parts_ = new QCheckBox("Camera 2: look for screws / bolts / washers");
  det_cam2_parts_->setToolTip("Off = camera 2 only looks for ArUco markers");
  det_cam2_rect_ = new QCheckBox("Camera 2: only inside the white rectangle");
  det_pale_ = new QCheckBox("Find pale washers (both cameras)");
  det_pale_->setToolTip(
    "Extra search for washers nearly the colour of the paper.\n"
    "Off = each check about a third faster");
  det_aruco_ = new QCheckBox("Detect ArUco markers (both cameras)");
  det_aruco_->setToolTip(
    "The tray markers 0-3: needed for part positions (/fastener_detector/pieces)");
  const std::pair<QCheckBox *, const char *> switches[] = {
    {det_rect_, "cam1_white_rect_only"}, {det_cam2_parts_, "cam2_detect_parts"},
    {det_cam2_rect_, "cam2_white_rect_only"}, {det_pale_, "find_pale_washers"},
    {det_aruco_, "aruco_enabled"}};
  for (const auto & sw : switches) {
    const std::string name = sw.second;
    connect(sw.first, &QCheckBox::toggled, this, [this, name](bool on) {
        setDetectorParam(rclcpp::Parameter(name, on));
      });
    swl->addWidget(sw.first);
  }
  v->addWidget(sw_box);

  // ---- tuning (both cameras) ----
  auto * t_box = new QGroupBox("Tuning (both cameras)");
  auto * form = new QFormLayout(t_box);
  det_every_ = new QSpinBox();
  det_every_->setRange(1, 300);
  det_every_->setSuffix(" frames");
  det_every_->setToolTip("Look for parts on every Nth camera frame (1 = every frame)");
  det_score_ = new QDoubleSpinBox();
  det_score_->setRange(0.0, 1.0);
  det_score_->setSingleStep(0.05);
  det_score_->setDecimals(2);
  det_score_->setToolTip(
    "Hide detections scoring below this. Screws/bolts 0.6-1.0 (0.4 if no thread\n"
    "was seen), washers 0.5-1.0, top-view hex heads 0.5");
  det_smooth_ = new QSpinBox();
  det_smooth_->setRange(1, 30);
  det_smooth_->setSuffix(" checks");
  det_smooth_->setToolTip(
    "Counts = the most common result over this many checks (1 = no smoothing)");
  det_width_ = new QComboBox();
  for (int wv : {480, 640, 800, 960, 1280, 1920}) {
    det_width_->addItem(QString("%1 px").arg(wv), wv);
  }
  det_width_->addItem("Original size", 0);
  det_width_->setToolTip(
    "Frames wider than this are made smaller before detection.\n"
    "Smaller = faster, but threads need ~30 px of shank to be seen");
  connect(det_every_, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int n) {
      setDetectorParam(rclcpp::Parameter("detect_every", n));
    });
  connect(det_score_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
    [this](double s) {setDetectorParam(rclcpp::Parameter("min_score", s));});
  connect(det_smooth_, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int n) {
      setDetectorParam(rclcpp::Parameter("smooth_checks", n));
    });
  connect(det_width_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
    [this](int) {
      setDetectorParam(rclcpp::Parameter("max_width", det_width_->currentData().toInt()));
    });
  form->addRow("Check every", det_every_);
  form->addRow("Min score", det_score_);
  form->addRow("Count smoothing", det_smooth_);
  form->addRow("Max frame width", det_width_);
  auto * reload = button("Show current", "Set the boxes back to the detector's values");
  connect(reload, &QPushButton::clicked, this, [this]() {
      det_loaded_ = false;
      for (auto & c : det_cams_) {c.source_loaded = false;}
    });
  form->addRow(reload);
  v->addWidget(t_box);
  v->addStretch(1);

  det_controls_ = {det_rect_, det_cam2_parts_, det_cam2_rect_, det_pale_, det_aruco_,
    det_every_, det_score_, det_smooth_, det_width_, reload};
  for (auto * c : det_controls_) {c->setEnabled(false);}
  for (auto & c : det_cams_) {
    for (auto * x : c.controls) {x->setEnabled(false);}
  }
  return w;
}

void ControlPanel::restartCameras()
{
  // 1. the Windows streams: the watcher (scripts/start_detector.sh, run by
  //    lab.launch.py) restarts both on SIGUSR1
  const std::string pid_file = std::string(std::getenv("HOME") ? std::getenv("HOME") : "") +
    "/.ros/c2_camera_streams.pid";
  pid_t pid = 0;
  {
    std::ifstream in(pid_file);
    in >> pid;
  }
  if (pid > 0 && ::kill(pid, 0) == 0 && ::kill(pid, SIGUSR1) == 0) {
    addLog("panel: restarting the camera streams (watcher pid " + std::to_string(pid) +
      "): ~10-30 s, the camera readers reconnect by themselves");
  } else {
    addLog("panel: camera stream watcher not running (lab.launch.py camera_streams:=true "
      "starts it; or run scripts/start_detector.sh) - only reopening the camera readers");
  }
  // 2. the ROS readers: reopen now (they also keep retrying until the streams are up)
  for (const auto & cl : reopen_clients_) {
    const std::string name = cl->get_service_name();
    if (!cl->service_is_ready()) {
      addLog("panel: " + name + " not running");
      continue;
    }
    cl->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>(),
      [this, name](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
        const auto r = f.get();
        addLog("panel: " + name + " -> " + (r->success ? "" : "FAILED: ") + r->message);
      });
  }
  // 3. the detector's cameras (both, if running)
  detectorCommand(0, "restart");
}

void ControlPanel::detectorCommand(int cam, const std::string & cmd)
{
  if (!det_cmd_client_ || !det_cmd_client_->service_is_ready()) {
    addLog("panel: fastener detector not running headless (/fastener_detector/command)");
    return;
  }
  auto req = std::make_shared<custom_interfaces::srv::TaskCommand::Request>();
  req->command = (cam == 1 ? "cam2:" : "") + cmd;
  const std::string shown = req->command;
  det_cmd_client_->async_send_request(
    req, [this, shown](rclcpp::Client<custom_interfaces::srv::TaskCommand>::SharedFuture f) {
      const auto r = f.get();
      addLog("panel: detector " + shown + " -> " + (r->success ? "" : "REFUSED: ") + r->message);
    });
}

void ControlPanel::setDetectorParam(const rclcpp::Parameter & p)
{
  if (!det_loaded_) {return;}     // widgets being filled from the detector
  if (!det_params_ || !det_params_->service_is_ready()) {
    addLog("panel: fastener detector not running (cannot set " + p.get_name() + ")");
    return;
  }
  const std::string what = p.get_name() + " = " + p.value_to_string();
  det_params_->set_parameters(
    {p}, [this, what](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
      const auto r = f.get();
      const bool ok = !r.empty() && r[0].successful;
      addLog("panel: detector " + what + (ok ? "" : " REFUSED: " + (r.empty() ? "" : r[0].reason)));
    });
}

void ControlPanel::refreshDetector()
{
  std::string js[2];
  double age[2] = {-1.0, -1.0};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = rclcpp::Clock(RCL_STEADY_TIME).now();
    for (int i = 0; i < 2; ++i) {
      js[i] = det_cams_[i].status;
      if (det_cams_[i].status_time.nanoseconds()) {
        age[i] = (now - det_cams_[i].status_time).seconds();
      }
    }
  }
  const bool service = det_cmd_client_ && det_cmd_client_->service_is_ready();
  bool any_alive = false;
  int settings_from = -1;
  for (int i = 0; i < 2; ++i) {
    auto & c = det_cams_[i];
    const bool alive = service && age[i] >= 0.0 && age[i] < 3.0;
    for (auto * x : c.controls) {x->setEnabled(alive);}
    if (!alive) {
      c.state->setText(age[i] < 0.0 ?
        "No headless detector (not started, or Tony's window: detector_gui:=true)" :
        QString("Detector not answering (last status %1 s ago)").arg(age[i], 0, 'f', 0));
      c.state->setStyleSheet("padding:3px; background:#e0e0e0;");
      c.stats->setText("-");
      c.counts->setText("-");
      c.source_loaded = false;
      continue;
    }
    any_alive = true;
    if (settings_from < 0) {settings_from = i;}
    const std::string & j = js[i];
    const bool running = jsonValue(j, "running") == "true";
    const std::string reason = jsonValue(j, "reason");
    const QString source = QString::fromStdString(jsonValue(j, "source"));
    const bool working = running && reason == "running";
    if (!running && source.isEmpty()) {
      c.state->setText("Off (no camera chosen) - pick one below and press Start");
      c.state->setStyleSheet("padding:3px; background:#e0e0e0;");
    } else {
      c.state->setText((running ? QString("Running: ") : QString("Stopped: ")) +
        QString::fromStdString(reason) + "  (" + source + ")");
      c.state->setStyleSheet(QString("padding:3px; background:") +
        (working ? "#a5d6a7;" : (running ? "#fff59d;" : (i == 0 ? "#ef9a9a;" : "#e0e0e0;"))));
    }
    const std::string area = jsonValue(j, "work_area_seen");
    const std::string age_s = jsonValue(j, "frame_age_s");
    c.stats->setText(QString(
        "%1 checks/s, camera %2 fps, detect %3 ms, frame %4, frame age %5, "
        "markers seen %6, white rectangle %7")
      .arg(jsonNumber(j, "checks_per_s"), 0, 'f', 1)
      .arg(jsonNumber(j, "cam_fps"), 0, 'f', 1)
      .arg(jsonNumber(j, "detect_ms"), 0, 'f', 0)
      .arg(QString::fromStdString(jsonValue(j, "frame_size")))
      .arg(age_s.empty() || age_s == "null" ? QString("-") :
           QString("%1 s").arg(jsonNumber(j, "frame_age_s"), 0, 'f', 2))
      .arg(static_cast<int>(jsonNumber(j, "markers_seen")))
      .arg(area == "true" ? "seen" : (area == "false" ? "NOT seen" : "-")));
    if (jsonValue(j, "parts_enabled") == "false") {
      c.counts->setText("Parts: off for this camera (ArUco markers only)");
    } else {
      QStringList counts;
      for (int k = 0; k < 3; ++k) {
        counts << QString("%1: %2").arg(TYPE_NAMES[k])
          .arg(static_cast<int>(jsonNumber(j, TYPES[k], 0.0)));
      }
      c.counts->setText("Counted (steady): " + counts.join(",  "));
    }
    if (!c.source_loaded) {
      const QSignalBlocker block(c.source);
      if (!source.isEmpty()) {c.source->setEditText(source);}
      c.source_loaded = true;
    }
  }
  for (auto * x : det_controls_) {x->setEnabled(any_alive);}
  if (!any_alive) {
    det_loaded_ = false;     // reload the settings when it comes back
    return;
  }
  if (!det_loaded_) {
    // fill the boxes from the detector without sending anything back
    const std::string & j = js[settings_from];
    const QSignalBlocker b1(det_rect_), b2(det_pale_), b3(det_aruco_), b4(det_every_),
      b5(det_score_), b6(det_smooth_), b7(det_width_), b8(det_cam2_parts_), b9(det_cam2_rect_);
    det_rect_->setChecked(jsonValue(j, "cam1_white_rect_only") == "true");
    det_cam2_parts_->setChecked(jsonValue(j, "cam2_detect_parts") == "true");
    det_cam2_rect_->setChecked(jsonValue(j, "cam2_white_rect_only") == "true");
    det_pale_->setChecked(jsonValue(j, "find_pale_washers") == "true");
    det_aruco_->setChecked(jsonValue(j, "aruco_enabled") == "true");
    det_every_->setValue(static_cast<int>(jsonNumber(j, "detect_every", 10)));
    det_score_->setValue(jsonNumber(j, "min_score", 0.0));
    det_smooth_->setValue(static_cast<int>(jsonNumber(j, "smooth_checks", 5)));
    const int width = static_cast<int>(jsonNumber(j, "max_width", 1280));
    int idx = det_width_->findData(width);
    if (idx < 0) {
      det_width_->addItem(QString("%1 px").arg(width), width);
      idx = det_width_->count() - 1;
    }
    det_width_->setCurrentIndex(idx);
    det_loaded_ = true;
  }
}

QWidget * ControlPanel::buildGuardTab()
{
  auto * w = new QWidget();
  auto * v = new QVBoxLayout(w);
  guard_state_ = new QLabel("no workspace guard");
  QFont f = guard_state_->font();
  f.setBold(true);
  guard_state_->setFont(f);
  guard_state_->setWordWrap(true);
  v->addWidget(guard_state_);

  guard_view_ = new QLabel("no picture yet (/workspace_guard/annotated_image/compressed)");
  guard_view_->setAlignment(Qt::AlignCenter);
  guard_view_->setMinimumSize(200, 150);
  guard_view_->setStyleSheet("background:#222; color:#aaa;");
  guard_view_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
  v->addWidget(guard_view_, 1);
  guard_img_info_ = new QLabel("");
  guard_img_info_->setStyleSheet("color:#666;");
  v->addWidget(guard_img_info_);

  guard_details_ = new QLabel("-");
  guard_details_->setWordWrap(true);
  guard_details_->setTextFormat(Qt::RichText);
  v->addWidget(guard_details_);

  auto * legend = new QLabel(
    "<span style='background:#4a6fd8;color:white'>&nbsp;blue&nbsp;</span> skin coloured but a "
    "table colour (ignored) &nbsp; "
    "<span style='background:#e6c619'>&nbsp;yellow&nbsp;</span> skin coloured, not moving / a "
    "shadow &nbsp; "
    "<span style='background:#d32f2f;color:white'>&nbsp;red&nbsp;</span> arm pixels &nbsp; "
    "<span style='color:#f57c00'><b>orange outline</b></span> arm blob that stops the robot "
    "&nbsp; <span style='color:#888'><b>grey outline</b></span> too small to count. "
    "The zone is the area between table markers 7-10.");
  legend->setWordWrap(true);
  legend->setTextFormat(Qt::RichText);
  v->addWidget(legend);

  auto * row = new QHBoxLayout();
  guard_debug_ = new QCheckBox("Debug overlay (colour every stage)");
  guard_debug_->setToolTip(
    "The guard's debug_overlay parameter: tint each stage of the arm test on its picture.\n"
    "Off = only the zone and the arm blobs are drawn");
  connect(guard_debug_, &QCheckBox::toggled, this, [this](bool on) {
      if (!guard_params_ || !guard_params_->service_is_ready()) {
        addLog("panel: workspace guard not running (cannot set debug_overlay)");
        return;
      }
      guard_params_->set_parameters(
        {rclcpp::Parameter("debug_overlay", on)},
        [this, on](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> fut) {
          const auto r = fut.get();
          addLog(std::string("panel: guard debug overlay -> ") + (on ? "on" : "off") +
          (!r.empty() && r[0].successful ? "" : " REFUSED"));
        });
    });
  row->addWidget(guard_debug_, 1);
  auto * reset = button("Reset",
      "Clear a latched stop and relearn the empty work area (keep it clear)");
  auto * learn = button("Learn background now",
      "Take the background from the next frame (the area must be clear NOW)");
  connect(reset, &QPushButton::clicked, this, [this]() {guardService(guard_reset_client_);});
  connect(learn, &QPushButton::clicked, this, [this]() {guardService(guard_learn_client_);});
  row->addWidget(reset);
  row->addWidget(learn);
  v->addLayout(row);
  return w;
}

void ControlPanel::guardService(rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client)
{
  if (!client || !client->service_is_ready()) {
    addLog("panel: workspace guard not running");
    return;
  }
  const std::string name = client->get_service_name();
  client->async_send_request(
    std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this, name](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
      const auto r = fut.get();
      addLog("panel: " + name + " -> " + (r->success ? "" : "FAILED: ") + r->message);
    });
}

// The guard's picture costs it a JPEG per frame: only subscribed while the
// Guard tab is open
void ControlPanel::setGuardView(bool on)
{
  if (!node_) {return;}
  if (!on) {
    guard_img_sub_.reset();
    return;
  }
  if (guard_img_sub_) {return;}
  guard_img_sub_ = node_->create_subscription<sensor_msgs::msg::CompressedImage>(
    "/workspace_guard/annotated_image/compressed", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::CompressedImage::SharedPtr m) {
      QImage img;
      img.loadFromData(m->data.data(), static_cast<int>(m->data.size()));
      if (img.isNull()) {return;}
      std::lock_guard<std::mutex> lock(mutex_);
      guard_image_ = img;
      guard_image_fresh_ = true;
      guard_image_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
    });
}

void ControlPanel::refreshGuard()
{
  QImage img;
  bool fresh;
  double img_age = -1.0, status_age = -1.0;
  std::string js;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = rclcpp::Clock(RCL_STEADY_TIME).now();
    fresh = guard_image_fresh_;
    if (fresh) {img = guard_image_;}
    guard_image_fresh_ = false;
    if (guard_image_time_.nanoseconds()) {img_age = (now - guard_image_time_).seconds();}
    if (guard_status_time_.nanoseconds()) {status_age = (now - guard_status_time_).seconds();}
    js = guard_status_;
  }
  if (fresh && guard_view_->width() > 10) {
    guard_view_->setPixmap(QPixmap::fromImage(img).scaled(
        guard_view_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
  }
  guard_img_info_->setText(!guard_img_sub_ ? "" : (img_age < 0 ? "no picture yet" :
    (img_age > 3.0 ? QString("picture %1 s old").arg(img_age, 0, 'f', 0) : "picture live")));

  const bool alive = status_age >= 0.0 && status_age < 3.0;
  if (!alive) {
    guard_state_->setText(status_age < 0.0 ?
      "Workspace guard not running (lab.launch.py workspace_guard:=true)" :
      QString("Workspace guard not answering (last status %1 s ago)").arg(status_age, 0, 'f', 0));
    guard_state_->setStyleSheet("padding:4px; background:#e0e0e0;");
    guard_details_->setText("-");
    guard_debug_loaded_ = false;
    return;
  }
  const bool stop = jsonValue(js, "stop") == "true";
  guard_state_->setText((stop ? QString("STOP: ") : QString("CLEAR: ")) +
    QString::fromStdString(jsonValue(js, "reason")));
  guard_state_->setStyleSheet(QString("padding:4px; background:") +
    (stop ? "#ef9a9a;" : "#a5d6a7;"));

  auto list = [&js](const std::string & key) {
      const std::regex re("\"" + key + "\"\\s*:\\s*\\[([^\\]]*)\\]");
      std::smatch m;
      return std::regex_search(js, m, re) ? QString::fromStdString(m[1].str()).trimmed() :
             QString();
    };
  auto pct = [&js](const std::string & key) {
      const std::string v = jsonValue(js, key);
      return v.empty() || v == "null" ? QString("-") :
             QString("%1%").arg(jsonNumber(js, key) * 100.0, 0, 'f', 1);
    };
  // arm blobs: their areas, from "blobs": [{"area": ..}, ...]
  QStringList areas;
  {
    const std::regex blobs_re("\"blobs\"\\s*:\\s*\\[(.*?)\\]\\s*,\\s*\"small_blobs\"");
    std::smatch bm;
    if (std::regex_search(js, bm, blobs_re)) {
      const std::string b = bm[1].str();
      const std::regex area_re("\"area\"\\s*:\\s*([0-9.]+)");
      for (std::sregex_iterator it(b.begin(), b.end(), area_re), end; it != end; ++it) {
        areas << QString::fromStdString((*it)[1].str());
      }
    }
  }
  const bool zone = jsonValue(js, "zone") != "null" && !jsonValue(js, "zone").empty();
  guard_details_->setText(QString(
      "<b>Markers</b> seen: [%1], zone from: [%2], zone %3<br>"
      "<b>Background</b>: %4 &nbsp; <b>Arm this frame</b>: %5 &nbsp; frames %6<br>"
      "<b>Arm blobs</b>: %7 &nbsp; too small: %8<br>"
      "<b>Share of the zone</b>: skin %9, table colour %10, moving %11, still %12, arm %13")
    .arg(list("markers_seen"), list("markers_used"), zone ? "found" : "<b>NOT found</b>")
    .arg(jsonValue(js, "learning_background") == "true" ? "<b>learning</b> (keep clear)" :
         "learned")
    .arg(jsonValue(js, "arm_present") == "true" ? "<b>yes</b>" : "no")
    .arg(static_cast<int>(jsonNumber(js, "frames")))
    .arg(areas.isEmpty() ? QString("none") : QString::number(areas.size()) + " (area " +
         areas.join(", ") + " px)")
    .arg(static_cast<int>(jsonNumber(js, "small_blobs")))
    .arg(pct("skin"), pct("table"), pct("moving"), pct("static"), pct("arm")));

  if (!guard_debug_loaded_ && guard_params_ && guard_params_->service_is_ready()) {
    guard_debug_loaded_ = true;
    guard_params_->get_parameters(
      {"debug_overlay"}, [this](std::shared_future<std::vector<rclcpp::Parameter>> fut) {
        const auto p = fut.get();
        if (p.empty()) {return;}
        std::lock_guard<std::mutex> lock(mutex_);
        guard_debug_value_ = p[0].as_bool() ? 1 : 0;
      });
  }
  int dbg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    dbg = guard_debug_value_;
    guard_debug_value_ = -1;
  }
  if (dbg >= 0) {
    const QSignalBlocker block(guard_debug_);
    guard_debug_->setChecked(dbg == 1);
  }
}

void ControlPanel::applyBins()
{
  std::string json = "{";
  std::set<int> used;
  for (const char * t : TYPES) {
    const int id = bin_choice_[t]->currentData().toInt();
    used.insert(id);
    if (json.size() > 1) {json += ", ";}
    json += "\"" + std::string(t) + "\": " + std::to_string(id);
  }
  json += "}";
  if (used.size() < 3) {
    addLog("panel: markers NOT changed - two types are set to the same marker");
    return;
  }
  std_msgs::msg::String m;
  m.data = json;
  set_bins_pub_->publish(m);
  addLog("panel: bin markers -> " + json);
  bins_loaded_ = false;     // show what scene_visualiser publishes back
}

QWidget * ControlPanel::buildLogTab()
{
  log_ = new QPlainTextEdit();
  log_->setReadOnly(true);
  log_->setMaximumBlockCount(500);
  QFont mono("Monospace");
  mono.setStyleHint(QFont::TypeWriter);
  mono.setPointSize(8);
  log_->setFont(mono);
  return log_;
}

// RViz's TF display (the first one in the Displays list), or nullptr
rviz_common::Display * ControlPanel::tfDisplay() const
{
  auto * context = getDisplayContext();
  if (!context || !context->getRootDisplayGroup()) {return nullptr;}
  auto * root = context->getRootDisplayGroup();
  for (int i = 0; i < root->numDisplays(); ++i) {
    auto * d = root->getDisplayAt(i);
    if (d && d->getClassId() == "rviz_default_plugins/TF") {return d;}
  }
  return nullptr;
}

void ControlPanel::setTfDisplay(bool on)
{
  auto * d = tfDisplay();
  if (!d) {
    QMessageBox::information(this, "Show TF frames",
      "There is no TF display in this RViz config. Add one with Add > TF.");
    return;
  }
  d->setEnabled(on);
}

void ControlPanel::openTfTree()
{
  try {
    ament_index_cpp::get_package_share_directory("rqt_tf_tree");
  } catch (const std::exception &) {
    QMessageBox::information(this, "TF tree",
      "rqt_tf_tree is not installed (sudo apt install ros-humble-rqt-tf-tree).\n"
      "Instead, in a terminal: ros2 run tf2_tools view_frames  (writes frames.pdf)");
    return;
  }
  if (!QProcess::startDetached("ros2", {"run", "rqt_tf_tree", "rqt_tf_tree", "--force-discover"})) {
    QMessageBox::warning(this, "TF tree", "Could not start ros2 run rqt_tf_tree rqt_tf_tree");
  }
}

void ControlPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  subscribe();
  timer_->start(100);
}

void ControlPanel::subscribe()
{
  using std::placeholders::_1;
  cmd_client_ = node_->create_client<custom_interfaces::srv::TaskCommand>("/task_manager/command");
  magnet_client_ = node_->create_client<custom_interfaces::srv::SetMagnet>("/set_magnet");
  const auto latched = rclcpp::QoS(1).transient_local();

  state_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/task_manager/state", latched, [this](std_msgs::msg::String::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      state_ = m->data;
      state_time_ = node_->now();
    });
  sorted_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/task_manager/sorted", latched, [this](std_msgs::msg::String::SharedPtr m) {
      static const std::regex entry("\"(\\w+)\"\\s*:\\s*(\\d+)");
      std::lock_guard<std::mutex> lock(mutex_);
      for (std::sregex_iterator it(m->data.begin(), m->data.end(), entry), end; it != end; ++it) {
        sorted_[(*it)[1].str()] = std::stoi((*it)[2].str());
      }
    });
  // On tray: only the counts the task manager read in DETECTING / VERIFYING
  // (arm settled over the tray), held until the next one - not the live
  // detector, which changes while the arm moves or covers the tray
  pieces_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/task_manager/tray_count", latched, [this](std_msgs::msg::String::SharedPtr m) {
      std::map<std::string, int> n;
      for (const char * t : TYPES) {n[t] = static_cast<int>(jsonNumber(m->data, t, 0.0));}
      std::lock_guard<std::mutex> lock(mutex_);
      on_tray_ = n;
      have_pieces_ = true;
      pieces_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
      pieces_when_ = jsonValue(m->data, "when");
      pieces_clock_ms_ = QDateTime::currentMSecsSinceEpoch();
    });
  set_bins_pub_ = node_->create_publisher<std_msgs::msg::String>("/cell/set_bin_markers", 10);
  marker_types_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/cell/bin_marker_types", latched, [this](std_msgs::msg::String::SharedPtr m) {
      static const std::regex entry("\"(\\w+)\"\\s*:\\s*(-?\\d+)");
      std::map<std::string, int> ids;
      for (std::sregex_iterator it(m->data.begin(), m->data.end(), entry), end; it != end; ++it) {
        ids[(*it)[1].str()] = std::stoi((*it)[2].str());
      }
      std::lock_guard<std::mutex> lock(mutex_);
      marker_of_ = ids;
      bins_fresh_ = true;
    });
  bins_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/cell/bin_labels", latched, [this](std_msgs::msg::String::SharedPtr m) {
      static const std::regex entry("\"bin_(\\d+)\"\\s*:\\s*\"([^\"]*)\"");
      std::map<std::string, int> where;
      for (std::sregex_iterator it(m->data.begin(), m->data.end(), entry), end; it != end; ++it) {
        if (!(*it)[2].str().empty()) {where[(*it)[2].str()] = std::stoi((*it)[1].str());}
      }
      std::lock_guard<std::mutex> lock(mutex_);
      bin_of_ = where;
      bins_fresh_ = true;
    });
  magnet_sub_ = node_->create_subscription<std_msgs::msg::Float32>(
    "/gripper/state", 10, [this](std_msgs::msg::Float32::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      magnet_ = m->data;
      magnet_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
    });
  joint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::SharedPtr) {
      std::lock_guard<std::mutex> lock(mutex_);
      joint_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
    });
  log_sub_ = node_->create_subscription<rcl_interfaces::msg::Log>(
    "/rosout", rclcpp::QoS(100), [this](rcl_interfaces::msg::Log::SharedPtr m) {
      bool ours = false;
      for (const char * n : LOG_NODES) {
        if (m->name == n) {ours = true;}
      }
      if (!ours || m->level < rcl_interfaces::msg::Log::INFO) {return;}
      const char * lvl = m->level >= rcl_interfaces::msg::Log::ERROR ? "ERROR" :
      (m->level >= rcl_interfaces::msg::Log::WARN ? "WARN " : "INFO ");
      const auto t = QDateTime::fromMSecsSinceEpoch(
        static_cast<qint64>(m->stamp.sec) * 1000 + m->stamp.nanosec / 1000000);
      addLog(t.toString("HH:mm:ss").toStdString() + " " + lvl + " [" + m->name + "] " + m->msg);
    });
  guard_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    "/workspace_guard/stop", rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::Bool::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      guard_stop_ = m->data;
      guard_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
    });
  guard_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/workspace_guard/status", 10, [this](std_msgs::msg::String::SharedPtr m) {
      static const std::regex reason_re("\"reason\"\\s*:\\s*\"([^\"]*)\"");
      std::smatch r;
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::regex_search(m->data, r, reason_re)) {
        guard_reason_ = r[1].str();
      }
      guard_status_ = m->data;     // the Guard tab shows all of it
      guard_status_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
    });
  guard_learn_client_ = node_->create_client<std_srvs::srv::Trigger>(
    "/workspace_guard/reset_learn_now");
  guard_params_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/workspace_guard");
  guard_reset_client_ = node_->create_client<std_srvs::srv::Trigger>("/workspace_guard/reset");
  guard_enable_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/workspace_guard/enable", 10);
  guard_active_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    "/workspace_guard/active", rclcpp::QoS(1).reliable().transient_local(),
    [this](std_msgs::msg::Bool::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      guard_active_ = m->data ? 1 : 0;
    });
  det_cmd_client_ = node_->create_client<custom_interfaces::srv::TaskCommand>(
    "/fastener_detector/command");
  det_params_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/fastener_detector");
  for (const char * srv : {"/wrist_video_source/reopen", "/overhead_video_source/reopen"}) {
    reopen_clients_.push_back(node_->create_client<std_srvs::srv::Trigger>(srv));
  }
  const char * const det_status_topics[2] = {
    "/fastener_detector/status", "/fastener_detector/cam2/status"};
  for (int i = 0; i < 2; ++i) {
    det_cams_[i].status_sub = node_->create_subscription<std_msgs::msg::String>(
      det_status_topics[i], latched, [this, i](std_msgs::msg::String::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        det_cams_[i].status = m->data;
        det_cams_[i].status_time = rclcpp::Clock(RCL_STEADY_TIME).now();
      });
  }
  subscribeCamera(0);
  subscribeCamera(1);
  subscribeExtras();
  subscribeDepth();
}

void ControlPanel::subscribeCamera(int i)
{
  auto & c = cams_[i];
  c.compressed_sub.reset();
  c.raw_sub.reset();
  const std::string topic = c.topic.toStdString();
  if (topic.empty()) {return;}
  const auto qos = rclcpp::SensorDataQoS();
  if (c.topic.endsWith("/compressed")) {
    c.compressed_sub = node_->create_subscription<sensor_msgs::msg::CompressedImage>(
      topic, qos, [this, i](sensor_msgs::msg::CompressedImage::SharedPtr m) {
        QImage img;
        img.loadFromData(m->data.data(), static_cast<int>(m->data.size()));
        if (img.isNull()) {return;}
        std::lock_guard<std::mutex> lock(mutex_);
        cams_[i].image = img;
        cams_[i].fresh = true;
        cams_[i].stamp = rclcpp::Clock(RCL_STEADY_TIME).now();
      });
  } else {
    c.raw_sub = node_->create_subscription<sensor_msgs::msg::Image>(
      topic, qos, [this, i](sensor_msgs::msg::Image::SharedPtr m) {
        QImage img = toQImage(*m);
        if (img.isNull()) {return;}
        if (img.width() > 960) {img = img.scaledToWidth(960, Qt::SmoothTransformation);}
        std::lock_guard<std::mutex> lock(mutex_);
        cams_[i].image = img;
        cams_[i].fresh = true;
        cams_[i].stamp = rclcpp::Clock(RCL_STEADY_TIME).now();
      });
  }
}

void ControlPanel::resubscribeCameras()
{
  for (int i = 0; i < 2; ++i) {
    const int idx = cams_[i].view_choice->findData(cams_[i].topic_edit->text().trimmed());
    cams_[i].view_choice->setCurrentIndex(idx >= 0 ? idx : cams_[i].view_choice->count() - 1);
    if (cams_[i].topic_edit->text() != cams_[i].topic) {
      cams_[i].topic = cams_[i].topic_edit->text().trimmed();
      if (node_) {subscribeCamera(i);}
      Q_EMIT configChanged();
    }
  }
}

void ControlPanel::addLog(const std::string & line)
{
  std::lock_guard<std::mutex> lock(mutex_);
  new_logs_.push_back(line);
  last_status_ = line;
}

bool ControlPanel::taskIdle() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_.rfind("READY", 0) == 0 || state_.rfind("DONE", 0) == 0 ||
         state_.rfind("ERROR", 0) == 0 || state_ == "no task_manager";
}

void ControlPanel::sendCommand(const QString & cmd)
{
  if (!cmd_client_ || !cmd_client_->service_is_ready()) {
    addLog("panel: task_manager is not running (/task_manager/command)");
    return;
  }
  auto req = std::make_shared<custom_interfaces::srv::TaskCommand::Request>();
  req->command = cmd.toStdString();
  const std::string c = req->command;
  cmd_client_->async_send_request(
    req, [this, c](rclcpp::Client<custom_interfaces::srv::TaskCommand>::SharedFuture f) {
      const auto r = f.get();
      addLog(std::string("panel: ") + c + " -> " + (r->success ? "" : "REFUSED: ") + r->message);
    });
}

void ControlPanel::setMagnet(double pct)
{
  if (pct > 0.0 && !taskIdle()) {
    addLog("panel: magnet test refused - the task is running");
    return;
  }
  if (!magnet_client_ || !magnet_client_->service_is_ready()) {
    addLog("panel: /set_magnet not available (is gripper_bridge running?)");
    return;
  }
  auto req = std::make_shared<custom_interfaces::srv::SetMagnet::Request>();
  req->strength_percent = static_cast<float>(pct);
  magnet_client_->async_send_request(
    req, [this](rclcpp::Client<custom_interfaces::srv::SetMagnet>::SharedFuture f) {
      const auto r = f.get();
      addLog(std::string("panel: magnet -> ") + (r->success ? "" : "FAILED: ") + r->message);
    });
}

void ControlPanel::refresh()
{
  std::string state, status;
  std::map<std::string, int> tray, sorted;
  bool have_pieces;
  double pieces_age = 1e9;
  float magnet;
  std::vector<std::string> logs;
  QImage imgs[2];
  bool fresh[2];
  double cam_age[2];
  double joint_age = -1.0, magnet_age = -1.0, guard_age = -1.0;
  bool guard_stop = true;
  std::string guard_reason;
  int guard_active = -1;
  const auto now = rclcpp::Clock(RCL_STEADY_TIME).now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state = state_;
    status = last_status_;
    tray = on_tray_;
    sorted = sorted_;
    have_pieces = have_pieces_;
    if (have_pieces_) {pieces_age = (now - pieces_time_).seconds();}
    magnet = magnet_;
    logs.swap(new_logs_);
    for (int i = 0; i < 2; ++i) {
      fresh[i] = cams_[i].fresh;
      if (fresh[i]) {imgs[i] = cams_[i].image;}
      cams_[i].fresh = false;
      cam_age[i] = cams_[i].stamp.nanoseconds() ? (now - cams_[i].stamp).seconds() : -1.0;
    }
    joint_age = joint_time_.nanoseconds() ? (now - joint_time_).seconds() : -1.0;
    magnet_age = magnet_time_.nanoseconds() ? (now - magnet_time_).seconds() : -1.0;
    guard_age = guard_time_.nanoseconds() ? (now - guard_time_).seconds() : -1.0;
    guard_stop = guard_stop_;
    guard_reason = guard_reason_;
    guard_active = guard_active_;
  }

  // device table: connected = a message in the last 3 s
  const double dev_age[4] = {cam_age[0], cam_age[1], joint_age, magnet_age};
  for (int i = 0; i < 4; ++i) {
    const bool ok = dev_age[i] >= 0.0 && dev_age[i] < 3.0;
    device_labels_[i]->setText(ok ? "Connected" : "Not connected");
    device_labels_[i]->setStyleSheet(QString("padding:1px 4px; border-radius:3px; background:") +
      (ok ? "#a5d6a7;" : "#ef9a9a;"));
  }
  {
    // Workspace guard: heartbeat ~10 Hz; quiet for 1.5 s = not running
    const bool running = guard_age >= 0.0 && guard_age < 1.5;
    if (guard_active >= 0) {
      guard_switch_->setEnabled(true);
      if (guard_switch_->isChecked() != (guard_active == 1)) {
        const QSignalBlocker block(guard_switch_);
        guard_switch_->setChecked(guard_active == 1);
      }
    }
    if (guard_active == 0) {
      device_labels_[4]->setText("Off");
      device_labels_[4]->setToolTip("Switched off: the arm ignores the workspace guard");
      device_labels_[4]->setStyleSheet("padding:1px 4px; border-radius:3px; background:#ffcc80;");
    } else {
      std::string shown = !running ? "Not running" : (guard_stop ? "STOP" : "Clear");
      device_labels_[4]->setText(QString::fromStdString(shown));
      device_labels_[4]->setToolTip(
        running ? QString::fromStdString(guard_reason) :
        QString("No /workspace_guard/stop heartbeat (the real arm will not move without it)"));
      device_labels_[4]->setStyleSheet(QString("padding:1px 4px; border-radius:3px; background:") +
        (!running ? "#e0e0e0;" : (guard_stop ? "#ef9a9a;" : "#a5d6a7;")));
      if (running && guard_stop && !guard_reason.empty()) {shown += ": " + guard_reason;}
      if (shown != guard_shown_ && !guard_shown_.empty()) {
        addLog("panel: workspace guard -> " + shown);
      }
      guard_shown_ = shown;
    }
  }

  // state colour
  QString bg = "#ddd";
  if (state.rfind("ERROR", 0) == 0) {bg = "#ef9a9a";}
  else if (state.rfind("DONE", 0) == 0) {bg = "#a5d6a7";}
  else if (state.rfind("READY", 0) == 0) {bg = "#fff59d";}
  else if (state.rfind("TESTING", 0) == 0) {bg = "#b3e5fc";}
  else if (state != "no task_manager") {bg = "#c8e6c9";}
  state_label_->setText(QString::fromStdString(state));
  state_label_->setStyleSheet("padding:6px; border-radius:4px; background:" + bg + ";");
  status_label_->setText(QString::fromStdString(status));

  if (auto * d = tfDisplay()) {
    if (tf_check_->isChecked() != d->isEnabled()) {
      const QSignalBlocker block(tf_check_);
      tf_check_->setChecked(d->isEnabled());
    }
  }

  const bool idle = taskIdle();
  start_btn_->setEnabled(idle);
  stop_btn_->setEnabled(!idle);
  for (auto * b : test_buttons_) {b->setEnabled(idle);}

  int t_tot = 0, s_tot = 0;
  for (const char * t : TYPES) {
    const int n = tray.count(t) ? tray[t] : 0;
    const int s = sorted.count(t) ? sorted[t] : 0;
    t_tot += n;
    s_tot += s;
    tray_labels_[t]->setText(!have_pieces ? "-" : QString::number(n));
    sorted_labels_[t]->setText(QString::number(s));
  }
  tray_total_->setText(!have_pieces ? "-" : QString::number(t_tot));
  sorted_total_->setText(QString::number(s_tot));
  {
    std::string when;
    long long at_ms = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      when = pieces_when_;
      at_ms = pieces_clock_ms_;
    }
    (void)pieces_age;
    pieces_age_->setText(!have_pieces ?
      "On tray: not counted yet - counted when the task manager looks for parts (Start, Sort one, Pick + put back)" :
      QString("On tray: counted %1 while %2, held until the next count")
        .arg(QDateTime::fromMSecsSinceEpoch(at_ms).toString("HH:mm:ss"))
        .arg(QString::fromStdString(when)));
  }

  magnet_label_->setText(magnet < 0 ? "Magnet: no /gripper/state" :
    QString("Magnet: %1%").arg(magnet, 0, 'f', 0));
  magnet_label_->setStyleSheet(magnet > 0 ? "color:#c62828;" : "");

  for (const auto & l : logs) {
    QString line = QString::fromStdString(l);
    if (line.contains(" ERROR ")) {line = "<span style='color:#c62828'>" + line.toHtmlEscaped() + "</span>";}
    else if (line.contains(" WARN ")) {line = "<span style='color:#e65100'>" + line.toHtmlEscaped() + "</span>";}
    else {line = line.toHtmlEscaped();}
    log_->appendHtml(line);
  }

  {
    std::map<std::string, int> where, markers;
    bool fresh_bins;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      where = bin_of_;
      markers = marker_of_;
      fresh_bins = bins_fresh_;
      bins_fresh_ = false;
    }
    if (fresh_bins || !bins_loaded_) {
      for (const char * t : TYPES) {
        const auto it = where.find(t);
        bin_now_[t]->setText(it == where.end() ? "no bin" : binName(it->second));
        const auto m = markers.find(t);
        if (!bins_loaded_ && m != markers.end()) {
          const int idx = bin_choice_[t]->findData(m->second);
          if (idx >= 0) {bin_choice_[t]->setCurrentIndex(idx);}
        }
      }
      if (!markers.empty()) {bins_loaded_ = true;}
    }
  }

  refreshDetector();
  refreshGuard();
  refreshDepth();
  refreshExtras();

  for (int i = 0; i < 2; ++i) {
    auto & c = cams_[i];
    if (fresh[i] && c.view->width() > 10) {
      c.view->setPixmap(QPixmap::fromImage(imgs[i]).scaled(
          c.view->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    }
    c.info->setText(cam_age[i] < 0 ? "no image" :
      (cam_age[i] > 3.0 ? QString("%1 s old").arg(cam_age[i], 0, 'f', 0) : "live"));
  }
}

void ControlPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("Camera1Topic", cams_[0].topic);
  config.mapSetValue("OverheadTopic", cams_[1].topic);
}

void ControlPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString t;
  if (config.mapGetString("Camera1Topic", &t)) {cams_[0].topic = t; cams_[0].topic_edit->setText(t);}
  if (config.mapGetString("OverheadTopic", &t)) {cams_[1].topic = t; cams_[1].topic_edit->setText(t);}
  for (auto & c : cams_) {
    const int idx = c.view_choice->findData(c.topic);
    c.view_choice->setCurrentIndex(idx >= 0 ? idx : c.view_choice->count() - 1);
  }
  if (node_) {subscribeCamera(0); subscribeCamera(1);}
}

}  // namespace c2_control_panel

PLUGINLIB_EXPORT_CLASS(c2_control_panel::ControlPanel, rviz_common::Panel)
