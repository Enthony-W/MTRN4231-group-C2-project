// Tuning, Health, Stats and Planner tabs of the C2 control panel.
//
//  - Tuning:  the task manager's pick heights, magnet strengths and retract
//             distances, set live (the next pick uses them); Save writes
//             ~/.ros/c2_tuning.yaml, which task_manager.launch.py loads
//  - Health:  every node the lab launch starts: running / missing / twice,
//             plus the camera streams and the robot / gripper messages
//  - Stats:   /task_manager/events: parts sorted, failed picks, skips,
//             retries and cycle time per part; CSV export
//  - Planner: /manipulator/plan_status: one line per arm plan (time, IK
//             candidates, which was chosen and its cost)
#include "c2_control_panel/control_panel.hpp"

#include "ament_index_cpp/get_package_share_directory.hpp"

#include <signal.h>
#include <sys/types.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <regex>
#include <set>

#include <QDateTime>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QVBoxLayout>

namespace c2_control_panel
{

namespace
{
const char * const X_TYPES[] = {"hex_screw", "hex_bolt", "washer"};
const char * const X_TYPE_NAMES[] = {"Screws", "Bolts / nuts", "Washers"};

QString tuningFile()
{
  return QDir::homePath() + "/.ros/c2_tuning.yaml";
}

QPushButton * smallButton(const QString & text, const QString & tip)
{
  auto * b = new QPushButton(text);
  b->setToolTip(tip);
  b->setMinimumHeight(28);
  return b;
}

std::string jValue(const std::string & json, const std::string & key)
{
  const std::regex re("\"" + key + "\"\\s*:\\s*(?:\"((?:[^\"\\\\]|\\\\.)*)\"|([^,}\\s]+))");
  std::smatch m;
  if (!std::regex_search(json, m, re)) {return "";}
  return m[1].matched ? m[1].str() : m[2].str();
}

double jNumber(const std::string & json, const std::string & key, double fallback = 0.0)
{
  const std::string v = jValue(json, key);
  try {
    return v.empty() || v == "null" ? fallback : std::stod(v);
  } catch (const std::exception &) {
    return fallback;
  }
}

QString hhmmss(long long ms)
{
  return QDateTime::fromMSecsSinceEpoch(ms).toString("HH:mm:ss");
}

QString secondsText(double s)
{
  if (s < 0.0) {return "-";}
  const int t = static_cast<int>(std::lround(s));
  return t >= 60 ? QString("%1 min %2 s").arg(t / 60).arg(t % 60, 2, 10, QChar('0')) :
         QString("%1 s").arg(s, 0, 'f', 1);
}

long long nowMs()
{
  return QDateTime::currentMSecsSinceEpoch();
}

// The nodes the lab launch starts (lab.launch.py and what it includes)
struct ExpectedNode {const char * name; const char * what; const char * if_missing;};
const ExpectedNode EXPECTED_NODES[] = {
  {"/task_manager", "Task manager (Start / Stop, state machine)",
   "task_manager.launch.py - see its lines in the Log tab / launch.log"},
  {"/manipulator", "Arm planning + moves (actuation)",
   "actuation.launch.py; it waits for MoveIt"},
  {"/move_group", "MoveIt", "ur_moveit.launch.py (from actuation.launch.py)"},
  {"/gripper_bridge", "Magnet Arduino (/set_magnet, /gripper/state)",
   "check gripper_port (default /dev/ttyACM0) and the USB cable"},
  {"/scene_visualiser", "Tray, bin rack and bin place frames", "visualisation.launch.py"},
  {"/tray_localiser", "Overhead camera: tray + rack pose (/locate_tray)",
   "overhead_camera.launch.py"},
  {"/overhead_video_source", "Overhead camera reader (:8081 stream)",
   "overhead_camera.launch.py; is the Windows stream up? (Detector tab: Restart cameras)"},
  {"/wrist_video_source", "Wrist camera reader for the bin markers (:8082 stream)",
   "bin_tags.launch.py"},
  {"/bin_tag_detector", "Bin ArUco markers (bin scan at Start)", "bin_tags.launch.py"},
  {"/fastener_detector", "Parts on the tray (headless detector, cameras 1 + 2)",
   "fastener_detector.launch.py (mode headless) - Detector tab"},
  {"/workspace_guard", "Person / arm in the work area (overhead camera)",
   "only with workspace_guard:=true (the default); see the Guard tab and launch.log"},
  {"/controller_watch", "Logs every UR controller change to logs/controllers.txt",
   "lab.launch.py starts it (c2_bringup controller_watch.py)"},
};
}  // namespace

// =========================================================================
// Tuning
// =========================================================================

QWidget * ControlPanel::buildTuningTab()
{
  auto * inner = new QWidget();
  auto * v = new QVBoxLayout(inner);

  tune_state_ = new QLabel("Waiting for the task manager...");
  tune_state_->setWordWrap(true);
  tune_state_->setStyleSheet("padding:3px; background:#e0e0e0;");
  v->addWidget(tune_state_);

  auto * note = new QLabel(
    "Changes go to the task manager straight away and are used from the next pick / "
    "place. They are lost when it restarts unless you press Save.");
  note->setWordWrap(true);
  v->addWidget(note);

  auto make_box = [this](const std::string & param, double scale, double lo, double hi,
      int decimals, double step, const QString & suffix, const QString & tip,
      bool is_int = false, const QString & unset_text = "") {
      auto * b = new QDoubleSpinBox();
      b->setRange(lo, hi);
      b->setDecimals(decimals);
      b->setSingleStep(step);
      b->setSuffix(suffix);
      b->setKeyboardTracking(false);    // send when Enter / focus out, not per key
      b->setToolTip(tip + QString("\n(parameter %1)").arg(QString::fromStdString(param)));
      if (!unset_text.isEmpty()) {b->setSpecialValueText(unset_text);}
      TuneBox t;
      t.param = param;
      t.scale = scale;
      t.is_int = is_int;
      t.unset_below_zero = !unset_text.isEmpty();
      t.box = b;
      tune_boxes_.push_back(t);
      tune_controls_.push_back(b);
      const TuneBox copy = t;
      connect(b, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
        [this, copy](double w) {
          // Leaving "not set" / "same as all": start from the value in use
          // (the type's current height / the all-types strength), not from
          // the bottom of the range (0 mm would put the magnet on the table)
          const double prev = copy.box->property("prev").toDouble();
          if (copy.unset_below_zero && prev < 0.0 && w >= 0.0 && w <= copy.box->singleStep()) {
            w = inUseValue(copy.param);
            const QSignalBlocker block(copy.box);
            copy.box->setValue(w);
          }
          copy.box->setProperty("prev", w);
          updateEffective();
          if (!tune_loaded_) {return;}
          if (copy.is_int) {
            setTaskParam(rclcpp::Parameter(copy.param, static_cast<int64_t>(std::lround(w))));
          } else {
            const double value = copy.unset_below_zero && w < 0.0 ? -1.0 : w / copy.scale;
            setTaskParam(rclcpp::Parameter(copy.param, value));
          }
        });
      return b;
    };

  // ---- pick height ----
  auto * pick_box = new QGroupBox("Pick height (magnet face above the table / tray frame)");
  auto * pg = new QGridLayout(pick_box);
  pg->addWidget(new QLabel("All types"), 0, 0);
  pg->addWidget(make_box("pick_z_offset", 1000.0, -20.0, 100.0, 1, 0.5, " mm",
    "Pick height for every type (pick_z at launch): tray floor + part height"), 0, 1, 1, 2);
  pg->addWidget(new QLabel("<b>Type</b>"), 1, 0);
  pg->addWidget(new QLabel("<b>Change</b>"), 1, 1);
  pg->addWidget(new QLabel("<b>Or outright</b>"), 1, 2);
  pg->addWidget(new QLabel("<b>Picks at</b>"), 1, 3);
  for (int i = 0; i < 3; ++i) {
    const std::string t = X_TYPES[i];
    pg->addWidget(new QLabel(X_TYPE_NAMES[i]), i + 2, 0);
    pg->addWidget(make_box("pick_z_change_" + t, 1000.0, -30.0, 30.0, 1, 0.5, " mm",
      "Added to the all-types height for this type (washers: -8 mm)"), i + 2, 1);
    pg->addWidget(make_box("pick_z_" + t, 1000.0, -1.0, 100.0, 1, 0.5, " mm",
      "This type's height outright, ignoring the two boxes to the left.\n"
      "At the bottom of the range = not set", false, "not set"), i + 2, 2);
    auto * eff = new QLabel("-");
    tune_effective_[t] = eff;
    pg->addWidget(eff, i + 2, 3);
  }
  v->addWidget(pick_box);

  // ---- magnet ----
  auto * mag_box = new QGroupBox("Magnet strength while picking, holding and placing");
  auto * mg = new QGridLayout(mag_box);
  mg->addWidget(new QLabel("All types"), 0, 0);
  mg->addWidget(make_box("magnet_strength", 1.0, 0.0, 100.0, 0, 5.0, " %",
    "Magnet strength for every type"), 0, 1);
  for (int i = 0; i < 3; ++i) {
    const std::string t = X_TYPES[i];
    mg->addWidget(new QLabel(X_TYPE_NAMES[i]), i + 1, 0);
    mg->addWidget(make_box("magnet_strength_" + t, 1.0, -1.0, 100.0, 0, 5.0, " %",
      "This type's magnet strength. At the bottom of the range = same as all types",
      false, "same as all"), i + 1, 1);
  }
  v->addWidget(mag_box);

  // ---- moves ----
  auto * move_box = new QGroupBox("Moves");
  auto * form = new QFormLayout(move_box);
  form->addRow("Pick: approach / retract", make_box("pick_retract_dist", 1000.0, 0.0, 150.0, 0,
    5.0, " mm", "Straight-line move down to the part and back up"));
  form->addRow("Place: approach / retract", make_box("place_retract_dist", 1000.0, 0.0, 150.0,
    0, 5.0, " mm", "Straight-line move into the bin slot and back out"));
  form->addRow("Settle before a picture", make_box("settle_time", 1.0, 0.0, 10.0, 1, 0.5,
    " s", "Wait at the observe pose before trusting the wrist camera"));
  form->addRow("Failed picks before giving up", make_box("max_pick_attempts", 1.0, 1.0, 10.0,
    0, 1.0, "", "Picks in a row that leave the part on the tray before ERROR", true));
  form->addRow("Re-sends of a failed move", make_box("max_goal_retries", 1.0, 0.0, 5.0, 0,
    1.0, "", "A move that fails (planning) is sent again this many times, via home", true));
  // Bin drop-off depth: a parameter of scene_visualiser, not the task manager
  pullback_box_ = new QDoubleSpinBox();
  pullback_box_->setRange(-25.0, 50.0);
  pullback_box_->setDecimals(1);
  pullback_box_->setSingleStep(1.0);
  pullback_box_->setSuffix(" mm");
  pullback_box_->setKeyboardTracking(false);
  pullback_box_->setEnabled(false);
  pullback_box_->setToolTip(
    "Where the magnet stops in a bin, measured back from the slot target (12 mm inside\n"
    "the slot). Negative = deeper: -10 mm = 10 mm further into the bin. 0 = slot target,\n"
    "+12 to +16 mm = at the slot mouth. Used from the next place.\n"
    "(parameter place_pullback on /scene_visualiser; start-up value in cell_layout.yaml)");
  connect(pullback_box_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
    [this](double mm) {
      if (!pullback_loaded_) {return;}
      if (!sv_params_ || !sv_params_->service_is_ready()) {
        addLog("panel: scene_visualiser not running (cannot set place_pullback)");
        return;
      }
      writePlanFile(hhmmss(nowMs()).toStdString() +
        "  setting  scene_visualiser place_pullback = " +
        QString::number(mm / 1000.0, 'f', 4).toStdString() + " (bin drop-off depth " +
        QString::number(mm, 'f', 1).toStdString() + " mm)");
      sv_params_->set_parameters(
        {rclcpp::Parameter("place_pullback", mm / 1000.0)},
        [this, mm](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
          const auto r = f.get();
          const bool ok = !r.empty() && r[0].successful;
          addLog("panel: bin drop-off depth (place_pullback) = " +
            QString::number(mm, 'f', 1).toStdString() + " mm" +
            (ok ? "" : " REFUSED: " + (r.empty() ? std::string() : r[0].reason)));
          if (!ok) {     // show the value in use again
            pullback_loaded_ = false;
            pullback_requested_ = false;
          }
        });
    });
  form->addRow("Bin drop-off depth", pullback_box_);
  pullback_state_ = new QLabel("scene_visualiser: waiting...");
  pullback_state_->setStyleSheet("color:#666;");
  pullback_state_->setWordWrap(true);
  form->addRow(pullback_state_);
  v->addWidget(move_box);

  // ---- save ----
  auto * save_box = new QGroupBox("Keep these settings");
  auto * sv = new QVBoxLayout(save_box);
  auto * row = new QHBoxLayout();
  auto * reload = smallButton("Reload", "Read the values the task manager is using now");
  auto * save = smallButton("Save",
    "Write these values to ~/.ros/c2_tuning.yaml. task_manager.launch.py loads it\n"
    "at every launch (lab and sim), after its own values, so the saved ones win");
  auto * forget = smallButton("Forget saved",
    "Delete ~/.ros/c2_tuning.yaml: the next launch uses task_manager.launch.py's values");
  row->addWidget(reload);
  row->addWidget(save);
  row->addWidget(forget);
  sv->addLayout(row);
  tune_file_ = new QLabel();
  tune_file_->setWordWrap(true);
  sv->addWidget(tune_file_);
  v->addWidget(save_box);
  tune_controls_.push_back(save);
  connect(reload, &QPushButton::clicked, this, [this]() {
      tune_loaded_ = false;
      tune_requested_ = false;
      pullback_loaded_ = false;
      pullback_requested_ = false;
    });
  connect(save, &QPushButton::clicked, this, &ControlPanel::saveTuning);
  connect(forget, &QPushButton::clicked, this, &ControlPanel::forgetTuning);
  v->addStretch(1);
  showTuningFile();

  auto * scroll = new QScrollArea();
  scroll->setWidget(inner);
  scroll->setWidgetResizable(true);
  return scroll;
}

void ControlPanel::setTaskParam(const rclcpp::Parameter & p)
{
  if (!tm_params_ || !tm_params_->service_is_ready()) {
    addLog("panel: task manager not running (cannot set " + p.get_name() + ")");
    return;
  }
  const std::string what = p.get_name() + " = " + p.value_to_string();
  writePlanFile(hhmmss(nowMs()).toStdString() + "  setting  task_manager " + what);
  tm_params_->set_parameters(
    {p}, [this, what](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
      const auto r = f.get();
      const bool ok = !r.empty() && r[0].successful;
      addLog("panel: task manager " + what + (ok ? "" : " REFUSED: " +
        (r.empty() ? std::string() : r[0].reason)));
    });
}

double ControlPanel::inUseValue(const std::string & param) const
{
  auto value = [this](const std::string & name) {
      for (const auto & t : tune_boxes_) {
        if (t.param == name) {return t.box->value();}
      }
      return 0.0;
    };
  if (param.rfind("magnet_strength_", 0) == 0) {return value("magnet_strength");}
  if (param.rfind("pick_z_", 0) == 0) {
    const std::string type = param.substr(7);
    return value("pick_z_offset") + value("pick_z_change_" + type);
  }
  return 0.0;
}

void ControlPanel::updateEffective()
{
  auto value = [this](const std::string & param) {
      for (const auto & t : tune_boxes_) {
        if (t.param == param) {return t.box->value();}
      }
      return 0.0;
    };
  const double base = value("pick_z_offset");
  for (const char * t : X_TYPES) {
    const double outright = value(std::string("pick_z_") + t);
    const bool set = outright >= 0.0;
    const double mm = set ? outright : base + value(std::string("pick_z_change_") + t);
    const auto label = tune_effective_.find(t);
    if (label == tune_effective_.end()) {continue;}
    label->second->setText(QString("<b>%1 mm</b>%2").arg(mm, 0, 'f', 1)
      .arg(set ? " (outright)" : ""));
  }
}

void ControlPanel::refreshPullback()
{
  const bool ready = sv_params_ && sv_params_->service_is_ready();
  if (!ready) {
    pullback_loaded_ = false;
    pullback_requested_ = false;
    pullback_box_->setEnabled(false);
    pullback_state_->setText("scene_visualiser not running");
    return;
  }
  if (!pullback_loaded_ && !pullback_requested_) {
    pullback_requested_ = true;
    sv_params_->get_parameters(
      {"place_pullback"}, [this](std::shared_future<std::vector<rclcpp::Parameter>> f) {
        try {
          const auto ps = f.get();
          if (!ps.empty() && ps[0].get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            std::lock_guard<std::mutex> lock(mutex_);
            pullback_value_ = ps[0].as_double();
            pullback_new_ = true;
          }
        } catch (const std::exception & e) {
          addLog(std::string("panel: could not read place_pullback: ") + e.what());
        }
      });
  }
  bool fresh = false;
  double value = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pullback_new_) {
      fresh = true;
      value = pullback_value_;
      pullback_new_ = false;
    }
  }
  if (fresh) {
    const QSignalBlocker block(pullback_box_);
    pullback_box_->setValue(value * 1000.0);
    pullback_box_->setEnabled(true);
    pullback_loaded_ = true;
    writePlanFile(hhmmss(nowMs()).toStdString() + "  settings  scene_visualiser place_pullback = " +
      QString::number(value, 'f', 4).toStdString());
    pullback_state_->setText("Live on scene_visualiser: negative = deeper into the bin");
  }
}

void ControlPanel::refreshTuning()
{
  refreshPullback();
  const bool ready = tm_params_ && tm_params_->service_is_ready();
  if (!ready) {
    tune_loaded_ = false;
    tune_requested_ = false;
    for (auto * w : tune_controls_) {w->setEnabled(false);}
    tune_state_->setText("Task manager not running - start the launch to change these");
    tune_state_->setStyleSheet("padding:3px; background:#e0e0e0;");
    return;
  }
  if (!tune_loaded_ && !tune_requested_) {
    tune_requested_ = true;
    std::vector<std::string> names;
    for (const auto & t : tune_boxes_) {names.push_back(t.param);}
    tm_params_->get_parameters(
      names, [this](std::shared_future<std::vector<rclcpp::Parameter>> f) {
        std::map<std::string, double> values;
        try {
          for (const auto & p : f.get()) {
            if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
              values[p.get_name()] = p.as_double();
            } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
              values[p.get_name()] = static_cast<double>(p.as_int());
            }
          }
        } catch (const std::exception & e) {
          addLog(std::string("panel: could not read the task manager's settings: ") + e.what());
        }
        std::lock_guard<std::mutex> lock(mutex_);
        tune_values_ = values;
        tune_values_new_ = true;
      });
  }
  std::map<std::string, double> values;
  bool fresh = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (tune_values_new_) {
      values = tune_values_;
      fresh = true;
      tune_values_new_ = false;
    }
  }
  if (fresh) {
    int missing = 0;
    for (auto & t : tune_boxes_) {
      const auto it = values.find(t.param);
      const QSignalBlocker block(t.box);
      if (it == values.end()) {
        ++missing;
        t.box->setEnabled(false);
        continue;
      }
      const double w = t.unset_below_zero && it->second < 0.0 ? -1.0 : it->second * t.scale;
      t.box->setValue(w);
      t.box->setProperty("prev", w);
    }
    for (auto * w : tune_controls_) {w->setEnabled(true);}
    for (auto & t : tune_boxes_) {
      if (values.find(t.param) == values.end()) {t.box->setEnabled(false);}
    }
    updateEffective();
    tune_loaded_ = true;
    std::string snapshot;
    for (const auto & kv : values) {
      snapshot += " " + kv.first + "=" + QString::number(kv.second).toStdString();
    }
    writePlanFile(hhmmss(nowMs()).toStdString() + "  settings  task_manager" + snapshot);
    tune_state_->setText(missing ?
      QString("Connected - %1 setting(s) not in this task manager (rebuild it?)").arg(missing) :
      QString("Connected - showing the task manager's current values"));
    tune_state_->setStyleSheet(QString("padding:3px; background:") +
      (missing ? "#fff59d;" : "#a5d6a7;"));
  }
}

void ControlPanel::saveTuning()
{
  if (!tune_loaded_) {
    addLog("panel: tuning not saved - the task manager's values are not loaded");
    return;
  }
  const QString path = tuningFile();
  // the saved scene_visualiser lines, kept if it is not running now
  std::string old_scene;
  {
    std::ifstream old(path.toStdString());
    std::string line;
    bool in_scene = false;
    while (std::getline(old, line)) {
      if (!line.empty() && line[0] != ' ' && line[0] != '#') {
        in_scene = line.rfind("/scene_visualiser:", 0) == 0;
        continue;
      }
      if (in_scene && line.rfind("    ", 0) == 0) {old_scene += line + "\n";}
    }
  }
  QDir().mkpath(QFileInfo(path).absolutePath());
  std::ofstream out(path.toStdString());
  if (!out) {
    addLog("panel: could not write " + path.toStdString());
    return;
  }
  out << "# Saved by the C2 control panel (Tuning tab) "
      << QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm").toStdString() << "\n"
      << "# Loaded by task_manager.launch.py and visualisation.launch.py after their own\n"
      << "# values (these win): /task_manager settings, /scene_visualiser place_pullback.\n"
      << "# Delete this file (Tuning tab: Forget saved) to go back to the launch file.\n"
      << "/task_manager:\n  ros__parameters:\n";
  for (const auto & t : tune_boxes_) {
    if (!t.box->isEnabled()) {continue;}
    const double w = t.box->value();
    out << "    " << t.param << ": ";
    if (t.is_int) {
      out << std::lround(w);
    } else {
      const double value = t.unset_below_zero && w < 0.0 ? -1.0 : w / t.scale;
      out << QString::number(value, 'f', 4).toStdString();
    }
    out << "\n";
  }
  if (pullback_loaded_) {
    old_scene = "    place_pullback: " +
      QString::number(pullback_box_->value() / 1000.0, 'f', 4).toStdString() + "\n";
  }
  // (scene_visualiser not running: keep what was saved; an empty section
  // would not load, so none at all then)
  if (!old_scene.empty()) {
    out << "/scene_visualiser:\n  ros__parameters:\n" << old_scene;
  }
  out.close();
  addLog("panel: tuning saved to " + path.toStdString());
  showTuningFile();
}

void ControlPanel::forgetTuning()
{
  const QString path = tuningFile();
  if (!QFileInfo::exists(path)) {
    addLog("panel: no saved tuning to forget");
    return;
  }
  if (QMessageBox::question(this, "Forget saved settings?",
      "Delete " + path + "?\n\nThe values in use now stay until the task manager "
      "restarts; then it uses task_manager.launch.py's values.") != QMessageBox::Yes)
  {
    return;
  }
  if (std::remove(path.toStdString().c_str()) == 0) {
    addLog("panel: deleted " + path.toStdString());
  } else {
    addLog("panel: could not delete " + path.toStdString());
  }
  showTuningFile();
}

void ControlPanel::showTuningFile()
{
  const QFileInfo f(tuningFile());
  tune_file_->setText(f.exists() ?
    QString("Saved settings: %1, from %2. Loaded at every launch.")
      .arg(f.filePath(), f.lastModified().toString("ddd d MMM HH:mm")) :
    QString("Nothing saved: launches use task_manager.launch.py's values."));
}

// =========================================================================
// Health
// =========================================================================

QWidget * ControlPanel::buildHealthTab()
{
  auto * inner = new QWidget();
  auto * v = new QVBoxLayout(inner);
  auto * note = new QLabel(
    "Every node the lab launch starts, checked every 2 s. In RViz-only sim the camera "
    "readers, gripper bridge and guard are not started.");
  note->setWordWrap(true);
  v->addWidget(note);
  health_time_ = new QLabel("-");
  health_time_->setStyleSheet("color:#666;");
  v->addWidget(health_time_);
  health_table_ = new QLabel("-");
  health_table_->setTextFormat(Qt::RichText);
  health_table_->setWordWrap(true);
  health_table_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  v->addWidget(health_table_);
  auto * row = new QHBoxLayout();
  auto * check = smallButton("Check now", "Check the nodes again");
  row->addWidget(check);
  row->addStretch(1);
  v->addLayout(row);
  connect(check, &QPushButton::clicked, this, [this]() {health_tick_ = 0;});
  v->addStretch(1);
  auto * scroll = new QScrollArea();
  scroll->setWidget(inner);
  scroll->setWidgetResizable(true);
  return scroll;
}

void ControlPanel::refreshHealth()
{
  if (health_tick_-- > 0) {return;}
  health_tick_ = 20;    // refresh() runs every 100 ms: every 2 s

  std::map<std::string, int> count;
  try {
    for (const auto & n : node_->get_node_names()) {++count[n];}
  } catch (const std::exception & e) {
    health_table_->setText(QString("Could not list nodes: ") + e.what());
    return;
  }

  auto cell = [](const QString & text, const char * colour) {
      return QString("<td style='background:%1; padding:2px 6px;'>%2</td>").arg(colour, text);
    };
  QString html = "<table cellspacing='2'>";
  int missing = 0, twice = 0;
  for (const auto & e : EXPECTED_NODES) {
    const int n = count.count(e.name) ? count[e.name] : 0;
    QString state;
    const char * colour;
    if (n == 1) {
      state = "running";
      colour = "#a5d6a7";
    } else if (n == 0) {
      state = "MISSING";
      colour = "#ef9a9a";
      ++missing;
    } else {
      state = QString("RUNNING %1 TIMES").arg(n);
      colour = "#fff59d";
      ++twice;
    }
    html += "<tr>" + cell(QString("<b>%1</b>").arg(e.name), colour) + cell(state, colour) +
      cell(QString(e.what) + (n == 0 ? QString("<br><i>%1</i>").arg(e.if_missing) :
        n > 1 ? QString("<br><i>two copies fight over topics - close the old launch / "
                        "terminal</i>") : QString()), "transparent") + "</tr>";
  }

  // Windows camera streams (start_detector.sh supervisor)
  {
    QString state = "not started by the launch";
    const char * colour = "#e0e0e0";
    std::ifstream pid_file((QDir::homePath() + "/.ros/c2_camera_streams.pid").toStdString());
    long pid = 0;
    if (pid_file >> pid && pid > 0) {
      if (::kill(static_cast<pid_t>(pid), 0) == 0) {
        state = QString("running (pid %1)").arg(pid);
        colour = "#a5d6a7";
      } else {
        state = "STOPPED (pid file left over)";
        colour = "#ef9a9a";
      }
    }
    html += "<tr>" + cell("<b>camera streams</b>", colour) + cell(state, colour) +
      cell("Windows camera servers :8081 / :8082 (scripts/start_detector.sh)", "transparent") +
      "</tr>";
  }

  // Message checks: things a node can be up without (robot driver, Arduino, guard)
  double joint_age = -1.0, magnet_age = -1.0, guard_age = -1.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = rclcpp::Clock(RCL_STEADY_TIME).now();
    if (joint_time_.nanoseconds()) {joint_age = (now - joint_time_).seconds();}
    if (magnet_time_.nanoseconds()) {magnet_age = (now - magnet_time_).seconds();}
    if (guard_status_time_.nanoseconds()) {guard_age = (now - guard_status_time_).seconds();}
  }
  struct Msg {const char * name; double age; const char * what;};
  const Msg msgs[] = {
    {"/joint_states", joint_age, "robot driver: needs Play on the pendant (External Control)"},
    {"/gripper/state", magnet_age, "Arduino heartbeat via gripper_bridge"},
    {"/workspace_guard/status", guard_age, "the guard working on overhead camera frames"},
  };
  for (const auto & m : msgs) {
    const bool ok = m.age >= 0.0 && m.age < 3.0;
    const char * colour = ok ? "#a5d6a7" : "#ef9a9a";
    const QString state = m.age < 0.0 ? "never received" :
      ok ? QString("OK (%1 s ago)").arg(m.age, 0, 'f', 1) :
      QString("STALE (%1 s ago)").arg(m.age, 0, 'f', 0);
    html += "<tr>" + cell(QString("<b>%1</b>").arg(m.name), colour) + cell(state, colour) +
      cell(m.what, "transparent") + "</tr>";
  }
  // UR trajectory controller (controller_watch): the real robot should run
  // scaled_joint_trajectory_controller; NONE is normal while the pendant
  // program is stopped (controller_stopper)
  {
    std::string js;
    double age = -1.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      js = ctrl_watch_;
      if (ctrl_watch_time_.nanoseconds()) {
        age = (rclcpp::Clock(RCL_STEADY_TIME).now() - ctrl_watch_time_).seconds();
      }
    }
    QString state = "no controller_watch status";
    const char * colour = "#e0e0e0";
    QString info = "UR trajectory controller (changes logged to logs/controllers.txt)";
    if (!js.empty()) {
      const std::string active = jValue(js, "active_trajectory");
      const int changes = static_cast<int>(jNumber(js, "changes"));
      if (jValue(js, "controller_manager_up") != "true") {
        state = "controller manager not answering";
        colour = "#ef9a9a";
      } else if (active == "scaled_joint_trajectory_controller") {
        state = "scaled (correct)";
        colour = "#a5d6a7";
      } else if (active == "NONE") {
        state = "none active";
        colour = "#fff59d";
        info += " - normal while the pendant program is stopped";
      } else {
        state = QString::fromStdString(active) + " ACTIVE";
        colour = "#ef9a9a";
      }
      if (changes > 0) {
        info += QString("<br><i>%1 change(s), last: %2</i>").arg(changes)
          .arg(QString::fromStdString(jValue(js, "last_change")).toHtmlEscaped());
      }
    }
    (void)age;
    html += "<tr>" + cell("<b>trajectory controller</b>", colour) + cell(state, colour) +
      cell(info, "transparent") + "</tr>";
  }
  html += "</table>";
  health_table_->setText(html);
  health_time_->setText(QString("Checked %1 - %2 missing%3")
    .arg(QDateTime::currentDateTime().toString("HH:mm:ss")).arg(missing)
    .arg(twice ? QString(", %1 running twice").arg(twice) : QString()));
}

// =========================================================================
// Stats
// =========================================================================

QWidget * ControlPanel::buildStatsTab()
{
  auto * inner = new QWidget();
  auto * v = new QVBoxLayout(inner);
  auto * note = new QLabel(
    "From the task manager's events while this panel is open (since the panel started "
    "or Clear). Cycle time = choosing the part to its place in the bin.");
  note->setWordWrap(true);
  v->addWidget(note);
  stats_run_ = new QLabel("No run yet");
  stats_run_->setStyleSheet("padding:3px; background:#e0e0e0;");
  v->addWidget(stats_run_);
  stats_table_ = new QLabel();
  stats_table_->setTextFormat(Qt::RichText);
  v->addWidget(stats_table_);
  stats_totals_ = new QLabel();
  stats_totals_->setWordWrap(true);
  v->addWidget(stats_totals_);
  auto * row = new QHBoxLayout();
  auto * clear = smallButton("Clear", "Start the counts again");
  auto * csv = smallButton("Export CSV", "Save every part (type, result, times, cycle) "
    "and the totals per type as a CSV file");
  row->addWidget(clear);
  row->addWidget(csv);
  row->addStretch(1);
  v->addLayout(row);
  connect(clear, &QPushButton::clicked, this, &ControlPanel::clearStats);
  connect(csv, &QPushButton::clicked, this, &ControlPanel::exportStats);
  v->addWidget(new QLabel("Events"));
  stats_log_ = new QPlainTextEdit();
  stats_log_->setReadOnly(true);
  stats_log_->setMaximumBlockCount(500);
  stats_log_->setMinimumHeight(160);
  v->addWidget(stats_log_, 1);
  clearStats();
  auto * scroll = new QScrollArea();
  scroll->setWidget(inner);
  scroll->setWidgetResizable(true);
  return scroll;
}

void ControlPanel::clearStats()
{
  parts_.clear();
  part_ = PartRecord();
  in_part_ = false;
  stat_failed_.clear();
  stat_skipped_.clear();
  stat_retries_ = stat_goal_failed_ = stat_pauses_ = stat_errors_ = stat_aborts_ = 0;
  run_start_ = run_end_ = 0;
  if (stats_log_) {stats_log_->clear();}
}

void ControlPanel::finishPart(long long ms, const std::string & result)
{
  if (!in_part_) {return;}
  part_.finished = ms;
  part_.result = result;
  part_.n = static_cast<int>(parts_.size()) + 1;
  parts_.push_back(part_);
  in_part_ = false;
}

void ControlPanel::handleEvent(long long ms, const std::string & text)
{
  const auto space = text.find(' ');
  const std::string what = text.substr(0, space);
  const std::string arg = space == std::string::npos ? "" : text.substr(space + 1);
  stats_log_->appendPlainText(hhmmss(ms) + "  " + QString::fromStdString(text));
  writePlanFile(hhmmss(ms).toStdString() + "  event  " + text);

  if (what == "start") {
    run_start_ = ms;
    run_end_ = 0;
    in_part_ = false;
  } else if (what == "target") {
    if (!in_part_) {
      part_ = PartRecord();
      part_.started = ms;
      in_part_ = true;
    }
    part_.type = arg;     // may change after a failed pick
  } else if (what == "pick_failed") {
    ++stat_failed_[arg];
    if (in_part_) {++part_.failed_picks;}
  } else if (what == "retry") {
    ++stat_retries_;
    if (in_part_) {++part_.retries;}
  } else if (what == "goal_failed") {
    ++stat_goal_failed_;
  } else if (what == "skip") {
    ++stat_skipped_[arg];
    finishPart(ms, "skipped");
  } else if (what == "sorted") {
    if (!in_part_) {      // panel opened mid-part
      part_ = PartRecord();
      part_.type = arg;
      in_part_ = true;
    }
    finishPart(ms, "sorted");
  } else if (what == "paused") {
    ++stat_pauses_;
  } else if (what == "abort") {
    ++stat_aborts_;
    finishPart(ms, "aborted");
  } else if (what == "error") {
    ++stat_errors_;
    finishPart(ms, "error");
    if (run_start_) {run_end_ = ms;}
  } else if (what == "done" || what == "ready") {
    finishPart(ms, "stopped");
    if (run_start_ && !run_end_) {run_end_ = ms;}
  }
}

void ControlPanel::refreshStats()
{
  std::vector<std::pair<long long, std::string>> events;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    events.swap(new_events_);
  }
  for (const auto & e : events) {handleEvent(e.first, e.second);}

  // the run line ticks every refresh while running
  if (run_start_) {
    const bool running = run_end_ == 0;
    const double s = ((running ? nowMs() : run_end_) - run_start_) / 1000.0;
    stats_run_->setText(QString("%1 %2 - %3").arg(running ? "Running since" : "Last run from")
      .arg(hhmmss(run_start_)).arg(secondsText(s)));
    stats_run_->setStyleSheet(QString("padding:3px; background:") +
      (running ? "#a5d6a7;" : "#e0e0e0;"));
  }
  if (events.empty() && !stats_table_->text().isEmpty()) {return;}

  QString html = "<table cellspacing='4'><tr><th align='left'>Type</th><th>Sorted</th>"
    "<th>Failed picks</th><th>Skipped</th><th>Avg cycle</th><th>Best</th><th>Worst</th></tr>";
  int total_sorted = 0, total_failed = 0;
  double total_cycle = 0.0;
  int cycles = 0;
  for (int i = 0; i < 3; ++i) {
    const std::string t = X_TYPES[i];
    int sorted = 0, n = 0;
    double sum = 0.0, best = -1.0, worst = -1.0;
    for (const auto & p : parts_) {
      if (p.type != t || p.result != "sorted") {continue;}
      ++sorted;
      if (p.started == 0) {continue;}
      const double c = (p.finished - p.started) / 1000.0;
      sum += c;
      ++n;
      best = best < 0.0 ? c : std::min(best, c);
      worst = std::max(worst, c);
    }
    total_sorted += sorted;
    total_failed += stat_failed_[t];
    total_cycle += sum;
    cycles += n;
    html += QString("<tr><td>%1</td><td align='center'>%2</td><td align='center'>%3</td>"
      "<td align='center'>%4</td><td align='center'>%5</td><td align='center'>%6</td>"
      "<td align='center'>%7</td></tr>")
      .arg(X_TYPE_NAMES[i]).arg(sorted).arg(stat_failed_[t]).arg(stat_skipped_[t])
      .arg(n ? secondsText(sum / n) : QString("-")).arg(secondsText(best)).arg(secondsText(worst));
  }
  html += "</table>";
  stats_table_->setText(html);
  const int attempts = total_sorted + total_failed;
  stats_totals_->setText(QString(
      "Sorted %1 parts, avg cycle %2. Picks that held the part: %3. "
      "Move re-sends: %4, moves given up: %5, guard pauses: %6, errors: %7, aborts: %8.")
    .arg(total_sorted).arg(cycles ? secondsText(total_cycle / cycles) : QString("-"))
    .arg(attempts ? QString("%1/%2 (%3%)").arg(total_sorted).arg(attempts)
      .arg(100.0 * total_sorted / attempts, 0, 'f', 0) : QString("-"))
    .arg(stat_retries_).arg(stat_goal_failed_).arg(stat_pauses_).arg(stat_errors_)
    .arg(stat_aborts_));
}

void ControlPanel::exportStats()
{
  const QString suggested = QDir::homePath() + "/c2_run_" +
    QDateTime::currentDateTime().toString("yyyyMMdd_HHmm") + ".csv";
  const QString path = QFileDialog::getSaveFileName(this, "Export run stats", suggested,
    "CSV files (*.csv)");
  if (path.isEmpty()) {return;}
  std::ofstream out(path.toStdString());
  if (!out) {
    addLog("panel: could not write " + path.toStdString());
    return;
  }
  auto time = [](long long ms) {
      return ms ? QDateTime::fromMSecsSinceEpoch(ms).toString("yyyy-MM-dd HH:mm:ss.zzz")
        .toStdString() : std::string();
    };
  out << "part,type,result,started,finished,cycle_s,failed_picks,move_resends\n";
  for (const auto & p : parts_) {
    out << p.n << "," << p.type << "," << p.result << "," << time(p.started) << ","
        << time(p.finished) << ",";
    if (p.started) {
      out << QString::number((p.finished - p.started) / 1000.0, 'f', 2).toStdString();
    }
    out << "," << p.failed_picks << "," << p.retries << "\n";
  }
  out << "\ntype,sorted,failed_picks,skipped\n";
  for (const char * t : X_TYPES) {
    int sorted = 0;
    for (const auto & p : parts_) {
      if (p.type == t && p.result == "sorted") {++sorted;}
    }
    out << t << "," << sorted << "," << stat_failed_[t] << "," << stat_skipped_[t] << "\n";
  }
  out << "\nmove_resends," << stat_retries_ << "\nmoves_given_up," << stat_goal_failed_
      << "\nguard_pauses," << stat_pauses_ << "\nerrors," << stat_errors_
      << "\naborts," << stat_aborts_ << "\n";
  addLog("panel: run stats saved to " + path.toStdString());
}

// =========================================================================
// Planner
// =========================================================================

QWidget * ControlPanel::buildPlannerTab()
{
  auto * inner = new QWidget();
  auto * v = new QVBoxLayout(inner);
  auto * note = new QLabel(
    "Every arm move from the manipulator: \"pose\" = a MoveIt plan to an IK solution "
    "(the closest first; a second one is planned and the lower cost one is used), "
    "\"line\" = a straight approach / retract.");
  note->setWordWrap(true);
  v->addWidget(note);
  plan_last_label_ = new QLabel("No plans yet (manipulator not running, or not rebuilt)");
  plan_last_label_->setWordWrap(true);
  plan_last_label_->setStyleSheet("padding:3px; background:#e0e0e0;");
  v->addWidget(plan_last_label_);
  plan_totals_ = new QLabel("-");
  plan_totals_->setWordWrap(true);
  v->addWidget(plan_totals_);
  auto * row = new QHBoxLayout();
  auto * clear = smallButton("Clear", "Start the counts again");
  row->addWidget(clear);
  row->addStretch(1);
  v->addLayout(row);
  connect(clear, &QPushButton::clicked, this, &ControlPanel::clearPlanner);
  plan_file_label_ = new QLabel();
  plan_file_label_->setWordWrap(true);
  plan_file_label_->setStyleSheet("color:#666;");
  plan_file_label_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  v->addWidget(plan_file_label_);
  v->addWidget(new QLabel("Plans (newest at the bottom)"));
  plan_log_ = new QPlainTextEdit();
  plan_log_->setReadOnly(true);
  plan_log_->setMaximumBlockCount(500);
  plan_log_->setMinimumHeight(160);
  v->addWidget(plan_log_, 1);
  auto * scroll = new QScrollArea();
  scroll->setWidget(inner);
  scroll->setWidgetResizable(true);
  return scroll;
}

void ControlPanel::clearPlanner()
{
  plan_pose_ = plan_pose_failed_ = plan_line_ = plan_line_failed_ = 0;
  plan_compared_ = plan_compare_planned_ = plan_compare_chosen_ = plan_relaxed_ = 0;
  plan_time_sum_ = plan_time_max_ = 0.0;
  if (plan_log_) {plan_log_->clear();}
  if (plan_totals_) {plan_totals_->setText("-");}
}

void ControlPanel::handlePlan(long long ms, const std::string & j)
{
  const bool ok = jValue(j, "ok") == "true";
  const std::string kind = jValue(j, "kind");
  const double plan_s = jNumber(j, "plan_s", -1.0);
  const int ik = static_cast<int>(jNumber(j, "ik_solutions"));
  const int chosen = static_cast<int>(jNumber(j, "chosen"));
  const int primary = static_cast<int>(jNumber(j, "primary"));
  const int comparison = static_cast<int>(jNumber(j, "comparison"));
  const bool compared_ok = jValue(j, "comparison_planned") == "true";
  const bool relaxed = jValue(j, "relaxed_tolerance") == "true";
  const std::string err = jValue(j, "error");

  QString line = hhmmss(ms) + QString("  %1 %2 %3  %4")
    .arg(QString::fromStdString(jValue(j, "goal")), -5)
    .arg(QString::fromStdString(jValue(j, "stage")), -18)
    .arg(QString::fromStdString(kind), -4)
    .arg(ok ? "OK  " : "FAIL");
  if (kind == "pose") {
    ++plan_pose_;
    if (!ok) {++plan_pose_failed_;}
    if (plan_s >= 0.0) {
      plan_time_sum_ += plan_s;
      plan_time_max_ = std::max(plan_time_max_, plan_s);
    }
    if (comparison > 0) {
      ++plan_compared_;
      if (compared_ok) {++plan_compare_planned_;}
      if (chosen == comparison) {++plan_compare_chosen_;}
    }
    if (relaxed) {++plan_relaxed_;}
    line += QString("  plan %1 s, %2 IK").arg(plan_s, 0, 'f', 2).arg(ik);
    if (primary > 0) {
      const std::string pc = jValue(j, "primary_cost");
      line += QString(", #%1 cost %2").arg(primary)
        .arg(pc == "null" ? QString("invalid") : QString::number(jNumber(j, "primary_cost"), 'f', 3));
    }
    if (comparison > 0) {
      const std::string cc = jValue(j, "comparison_cost");
      line += !compared_ok ? QString(" vs #%1 no plan").arg(comparison) :
        QString(" vs #%1 cost %2").arg(comparison)
          .arg(cc == "null" ? QString("invalid") :
               QString::number(jNumber(j, "comparison_cost"), 'f', 3));
    }
    if (chosen > 0) {line += QString(" -> used #%1").arg(chosen);}
    if (relaxed) {line += " (relaxed joint tolerance)";}
  } else {
    ++plan_line_;
    if (!ok) {++plan_line_failed_;}
    const std::string f = jValue(j, "fraction");
    if (!f.empty() && f != "null") {
      line += QString("  path %1%").arg(100.0 * jNumber(j, "fraction"), 0, 'f', 0);
    }
  }
  line += QString(", total %1 s").arg(jNumber(j, "total_s"), 0, 'f', 2);
  if (!ok && !err.empty()) {line += "  - " + QString::fromStdString(err);}
  plan_log_->appendPlainText(line);
  writePlanFile(line.toStdString() + "\n          " + j);
  plan_last_ = j;
  plan_last_ms_ = ms;
  plan_last_label_->setText("Last: " + line.mid(10));
  plan_last_label_->setStyleSheet(QString("padding:3px; background:") +
    (ok ? "#a5d6a7;" : "#ef9a9a;"));

  plan_totals_->setText(QString(
      "Pose moves: %1 (%2 failed), avg plan %3 s, slowest %4 s.  Straight moves: %5 "
      "(%6 failed).<br>Second IK solution: tried %7 times, planned %8, used %9 "
      "(lower cost).  Relaxed tolerance needed: %10.<br>Manipulator total since it "
      "started: %11 OK, %12 failed.")
    .arg(plan_pose_).arg(plan_pose_failed_)
    .arg(plan_pose_ > 0 ? plan_time_sum_ / plan_pose_ : 0.0, 0, 'f', 2)
    .arg(plan_time_max_, 0, 'f', 2)
    .arg(plan_line_).arg(plan_line_failed_)
    .arg(plan_compared_).arg(plan_compare_planned_).arg(plan_compare_chosen_)
    .arg(plan_relaxed_)
    .arg(static_cast<int>(jNumber(j, "plans_ok"))).arg(static_cast<int>(jNumber(j, "plans_failed"))));
}

// <workspace>/logs/planner.txt (the workspace = 4 folders above this package's
// share folder: <ws>/install/c2_control_panel/share/c2_control_panel), else
// ~/.ros/c2_planner.txt. Appended to: every panel start adds a header line.
void ControlPanel::openPlanFile()
{
  QString dir;
  try {
    QDir ws(QString::fromStdString(
        ament_index_cpp::get_package_share_directory("c2_control_panel")));
    if (ws.cdUp() && ws.cdUp() && ws.cdUp() && ws.cdUp()) {
      dir = ws.absolutePath() + "/logs";
    }
  } catch (const std::exception &) {
  }
  if (dir.isEmpty() || !QDir().mkpath(dir)) {
    dir = QDir::homePath() + "/.ros";
    QDir().mkpath(dir);
    plan_file_path_ = dir + "/c2_planner.txt";
  } else {
    plan_file_path_ = dir + "/planner.txt";
  }
  plan_file_.open(plan_file_path_.toStdString(), std::ios::app);
  if (plan_file_) {
    plan_file_ << "\n===== control panel started "
               << QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss").toStdString()
               << " =====" << std::endl;
  }
  if (plan_file_label_) {
    plan_file_label_->setText(plan_file_ ?
      "Also saved (with the task manager's events) to " + plan_file_path_ :
      "Could not open " + plan_file_path_ + " - plans are not saved");
  }
}

void ControlPanel::writePlanFile(const std::string & line)
{
  if (!plan_file_) {return;}
  plan_file_ << line << std::endl;    // flushed: readable while running
}

void ControlPanel::refreshPlanner()
{
  std::vector<std::pair<long long, std::string>> plans;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    plans.swap(new_plans_);
  }
  for (const auto & p : plans) {handlePlan(p.first, p.second);}
}

// =========================================================================

void ControlPanel::subscribeExtras()
{
  tm_params_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/task_manager");
  sv_params_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/scene_visualiser");
  openPlanFile();
  ctrl_watch_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/controller_watch/status", rclcpp::QoS(1).transient_local(),
    [this](std_msgs::msg::String::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      ctrl_watch_ = m->data;
      ctrl_watch_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
    });
  events_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/task_manager/events", rclcpp::QoS(50), [this](std_msgs::msg::String::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      new_events_.emplace_back(nowMs(), m->data);
    });
  // latched: the last plan shows when the panel starts
  plan_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/manipulator/plan_status", rclcpp::QoS(10).transient_local(),
    [this](std_msgs::msg::String::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      new_plans_.emplace_back(nowMs(), m->data);
    });
}

void ControlPanel::refreshExtras()
{
  refreshTuning();
  refreshHealth();
  refreshStats();
  refreshPlanner();
}

}  // namespace c2_control_panel
