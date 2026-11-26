// Depth tab of the C2 control panel: what the wrist RealSense's depth sees.
//
//  - picture: /fastener_detector/depth_image/compressed, drawn by the
//    fastener detector (depth_view.py): the depth coloured by height above
//    the tray (or distance), every part's box, each washer / nut's measured
//    thickness, and the part the task manager chose to pick outlined in
//    magenta. Only subscribed while the tab is open (the detector only draws
//    it while someone looks).
//  - "When the part was chosen": /fastener_detector/depth_image/chosen/
//    compressed, latched: the first depth picture the chosen part was found
//    in, kept while the arm moves away.
//  - banner: /task_manager/target (latched JSON): the chosen part, its type
//    and thickness, and what happened to it. With no pick under way:
//    /task_manager/next_pick, the part the task manager would pick next
//    (its rule: nearest the robot base), also outlined in the picture.
//    The picture outlines the detector piece closest to the task manager's
//    position, never the detector's own screw -> bolt -> washer target.
//  - depth line: /fastener_detector/thickness, whether the depth arrives.
#include "c2_control_panel/control_panel.hpp"

#include <regex>
#include <string>

#include <QCheckBox>
#include <QComboBox>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QFont>
#include <QHBoxLayout>
#include <QLabel>
#include <QPixmap>
#include <QVBoxLayout>

namespace c2_control_panel
{

namespace
{
const char * const LIVE_TOPIC = "/fastener_detector/depth_image/compressed";
const char * const CHOSEN_TOPIC = "/fastener_detector/depth_image/chosen/compressed";

// one value from a flat JSON object: a "string"'s text, or the raw
// number / true / false / null; "" if missing
std::string value(const std::string & json, const std::string & key)
{
  const std::regex re("\"" + key + "\"\\s*:\\s*(?:\"([^\"]*)\"|([^,}\\]\\s]+))");
  std::smatch m;
  if (!std::regex_search(json, m, re)) {return "";}
  return m[1].matched ? m[1].str() : m[2].str();
}

QString typeName(const std::string & label)
{
  if (label == "hex_bolt") {return "Nut (hex_bolt)";}
  if (label == "washer") {return "Washer";}
  if (label == "hex_screw") {return "Screw (hex_screw)";}
  return QString::fromStdString(label);
}

QString thicknessText(const std::string & label, const std::string & thick)
{
  if (label != "hex_bolt" && label != "washer") {
    return "thickness not measured (only washers and nuts are)";
  }
  if (thick.empty() || thick == "null") {
    return "thickness not measured (no depth on it - see the depth line below)";
  }
  try {
    return QString("<b>%1 mm thick</b>").arg(std::stod(thick), 0, 'f', 1);
  } catch (const std::exception &) {
    return "thickness ?";
  }
}

QLabel * imageLabel(const QString & text)
{
  auto * l = new QLabel(text);
  l->setAlignment(Qt::AlignCenter);
  l->setMinimumSize(200, 150);
  l->setStyleSheet("background:#222; color:#aaa;");
  l->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
  l->setWordWrap(true);
  return l;
}
}  // namespace

QWidget * ControlPanel::buildDepthTab()
{
  auto * w = new QWidget();
  auto * v = new QVBoxLayout(w);

  depth_pick_ = new QLabel("No part chosen yet");
  depth_pick_->setTextFormat(Qt::RichText);
  depth_pick_->setWordWrap(true);
  depth_pick_->setStyleSheet("padding:4px; background:#e0e0e0;");
  depth_pick_->setToolTip(
    "/task_manager/target: the part the task manager chose to pick (nearest the robot), "
    "with the thickness the wrist depth camera measured. While nothing is being picked: "
    "/task_manager/next_pick, the part it would pick next (same rule).\n"
    "Washer up to 3 mm, nut 5 mm or more (thickness.py); in between or no depth: the "
    "colour camera's label is kept");
  v->addWidget(depth_pick_);

  auto * row = new QHBoxLayout();
  row->addWidget(new QLabel("Show"));
  depth_show_ = new QComboBox();
  depth_show_->addItem("Live");
  depth_show_->addItem("When the part was chosen");
  depth_show_->setToolTip(
    "Live: the depth camera now.\n"
    "When the part was chosen: the first depth picture the chosen part was found in "
    "(kept while the arm moves down to it and away)");
  connect(depth_show_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
      depth_show_chosen_ = i == 1;
      std::lock_guard<std::mutex> lock(mutex_);
      // redraw the picture of the view picked
      (depth_show_chosen_ ? depth_chosen_fresh_ : depth_live_fresh_) = true;
    });
  row->addWidget(depth_show_);
  row->addSpacing(12);
  row->addWidget(new QLabel("Colour by"));
  depth_mode_ = new QComboBox();
  depth_mode_->addItem("Height above tray", "height");
  depth_mode_->addItem("Distance from camera", "distance");
  depth_mode_->setToolTip(
    "Height above tray: a plane is fitted to the tray and each pixel coloured by its height "
    "(washers and nuts stand out).\nDistance: plain distance from the camera, near = red.\n"
    "Detector parameter depth_view_mode");
  connect(depth_mode_, QOverload<int>::of(&QComboBox::activated), this, [this](int i) {
      setDepthParam(rclcpp::Parameter(
        "depth_view_mode", depth_mode_->itemData(i).toString().toStdString()));
    });
  row->addWidget(depth_mode_);
  row->addWidget(new QLabel("red at"));
  depth_max_ = new QDoubleSpinBox();
  depth_max_->setRange(2.0, 60.0);
  depth_max_->setDecimals(0);
  depth_max_->setSuffix(" mm");
  depth_max_->setValue(12.0);
  depth_max_->setToolTip(
    "Height colouring: this height above the tray is red, the tray is dark blue.\n"
    "Detector parameter depth_view_max_mm");
  connect(depth_max_, &QDoubleSpinBox::editingFinished, this, [this]() {
      setDepthParam(rclcpp::Parameter("depth_view_max_mm", depth_max_->value()));
    });
  row->addWidget(depth_max_);
  row->addStretch(1);
  v->addLayout(row);

  // ---- depth smoothing on the wrist stream ----
  auto * frow = new QHBoxLayout();
  depth_spatial_ = new QCheckBox("Spatial smoothing");
  depth_spatial_->setToolTip(
    "RealSense spatial filter on the wrist stream. It smooths away every depth step smaller\n"
    "than 'keep steps over': at the RealSense default (20 mm) washers and nuts are flattened\n"
    "into the tray and get no thickness. Off by default. Detector depth_spatial_filter");
  depth_delta_ = new QSpinBox();
  depth_delta_->setRange(1, 50);
  depth_delta_->setSuffix(" mm");
  depth_delta_->setPrefix("keep steps over ");
  depth_delta_->setToolTip(
    "Spatial filter: depth steps bigger than this are kept as edges, smaller ones smoothed.\n"
    "2 mm keeps a washer (~1.5-3 mm) and a nut (5 mm+). Detector depth_smooth_delta_mm");
  depth_passes_ = new QSpinBox();
  depth_passes_->setRange(1, 5);
  depth_passes_->setPrefix("passes ");
  depth_passes_->setToolTip("Spatial filter passes (more = smoother). depth_spatial_passes");
  depth_temporal_ = new QCheckBox("Temporal smoothing");
  depth_temporal_->setToolTip(
    "RealSense temporal filter: averages each pixel over frames. Cuts noise without\n"
    "flattening edges (the parts are still while the arm waits). depth_temporal_filter");
  for (QWidget * x : std::initializer_list<QWidget *>{
      depth_spatial_, depth_delta_, depth_passes_, depth_temporal_})
  {
    x->setEnabled(false);
    depth_filter_controls_.push_back(x);
  }
  connect(depth_spatial_, &QCheckBox::toggled, this, [this](bool on) {
      depth_delta_->setEnabled(on && depth_filter_loaded_);
      depth_passes_->setEnabled(on && depth_filter_loaded_);
      if (depth_filter_loaded_) {setDepthParam(rclcpp::Parameter("depth_spatial_filter", on));}
    });
  connect(depth_temporal_, &QCheckBox::toggled, this, [this](bool on) {
      if (depth_filter_loaded_) {setDepthParam(rclcpp::Parameter("depth_temporal_filter", on));}
    });
  depth_delta_->setKeyboardTracking(false);
  depth_passes_->setKeyboardTracking(false);
  connect(depth_delta_, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int mm) {
      if (depth_filter_loaded_) {setDepthParam(rclcpp::Parameter("depth_smooth_delta_mm", mm));}
    });
  connect(depth_passes_, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int n) {
      if (depth_filter_loaded_) {setDepthParam(rclcpp::Parameter("depth_spatial_passes", n));}
    });
  frow->addWidget(new QLabel("Depth smoothing:"));
  frow->addWidget(depth_spatial_);
  frow->addWidget(depth_delta_);
  frow->addWidget(depth_passes_);
  frow->addWidget(depth_temporal_);
  frow->addStretch(1);
  v->addLayout(frow);

  depth_view_ = imageLabel(
    QString("no depth picture yet (%1)\nThe fastener detector draws it while this tab is open; "
    "it needs depth_source (the wrist stream started with --realsense)").arg(LIVE_TOPIC));
  v->addWidget(depth_view_, 1);
  depth_info_ = new QLabel("");
  depth_info_->setStyleSheet("color:#666;");
  v->addWidget(depth_info_);
  depth_source_ = new QLabel("-");
  depth_source_->setWordWrap(true);
  v->addWidget(depth_source_);

  auto * legend = new QLabel(
    "<span style='color:#c000c0'><b>magenta outline</b></span> = the part chosen to pick. "
    "Boxes: <span style='color:#0070ff'><b>screw</b></span>, "
    "<span style='color:#00a000'><b>nut</b></span> and "
    "<span style='color:#ff9000'><b>washer</b></span> with the measured thickness "
    "(<i>?mm</i> = no depth on it, e.g. shiny metal). Black = no depth.");
  legend->setWordWrap(true);
  legend->setTextFormat(Qt::RichText);
  v->addWidget(legend);
  return w;
}

void ControlPanel::subscribeDepth()
{
  // latched: the last choice shows when the panel starts
  pick_target_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/task_manager/target", rclcpp::QoS(1).transient_local(),
    [this](std_msgs::msg::String::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      pick_target_ = m->data;
    });
  next_pick_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/task_manager/next_pick", rclcpp::QoS(1).transient_local(),
    [this](std_msgs::msg::String::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      next_pick_ = m->data;
    });
  thickness_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/fastener_detector/thickness", rclcpp::QoS(10),
    [this](std_msgs::msg::String::SharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      thickness_status_ = m->data;
      thickness_time_ = rclcpp::Clock(RCL_STEADY_TIME).now();
    });
}

// The depth pictures cost the detector a plane fit and a JPEG each: only
// subscribed while the Depth tab is open
void ControlPanel::setDepthView(bool on)
{
  depth_tab_open_ = on;
  if (!node_) {return;}
  if (!on) {
    depth_live_sub_.reset();
    depth_chosen_sub_.reset();
    return;
  }
  if (depth_live_sub_) {return;}
  const auto store = [this](bool chosen) {
      return [this, chosen](sensor_msgs::msg::CompressedImage::SharedPtr m) {
               QImage img;
               img.loadFromData(m->data.data(), static_cast<int>(m->data.size()));
               if (img.isNull()) {return;}
               std::lock_guard<std::mutex> lock(mutex_);
               const auto now = rclcpp::Clock(RCL_STEADY_TIME).now();
               if (chosen) {
                 depth_chosen_ = img;
                 depth_chosen_fresh_ = true;
                 depth_chosen_time_ = now;
               } else {
                 depth_live_ = img;
                 depth_live_fresh_ = true;
                 depth_live_time_ = now;
               }
             };
    };
  depth_live_sub_ = node_->create_subscription<sensor_msgs::msg::CompressedImage>(
    LIVE_TOPIC, rclcpp::SensorDataQoS(), store(false));
  depth_chosen_sub_ = node_->create_subscription<sensor_msgs::msg::CompressedImage>(
    CHOSEN_TOPIC, rclcpp::QoS(1).transient_local(), store(true));
}

void ControlPanel::setDepthParam(const rclcpp::Parameter & p)
{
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

void ControlPanel::refreshDepthFilters()
{
  const bool ready = det_params_ && det_params_->service_is_ready();
  if (!ready) {
    depth_filter_loaded_ = false;
    depth_filter_requested_ = false;
    for (auto * x : depth_filter_controls_) {x->setEnabled(false);}
    return;
  }
  if (!depth_filter_loaded_ && !depth_filter_requested_) {
    depth_filter_requested_ = true;
    det_params_->get_parameters(
      {"depth_spatial_filter", "depth_smooth_delta_mm", "depth_spatial_passes",
        "depth_temporal_filter"},
      [this](std::shared_future<std::vector<rclcpp::Parameter>> f) {
        std::map<std::string, double> v;
        try {
          for (const auto & p : f.get()) {
            if (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
              v[p.get_name()] = p.as_bool() ? 1.0 : 0.0;
            } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
              v[p.get_name()] = static_cast<double>(p.as_int());
            }
          }
        } catch (const std::exception &) {
        }
        std::lock_guard<std::mutex> lock(mutex_);
        depth_filter_values_ = v;
        depth_filter_new_ = true;
      });
  }
  std::map<std::string, double> v;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!depth_filter_new_) {return;}
    depth_filter_new_ = false;
    v = depth_filter_values_;
  }
  if (v.size() < 4) {      // an older detector without these parameters
    depth_spatial_->setToolTip(depth_spatial_->toolTip() +
      "\n(the running detector has no depth filter parameters - rebuild it)");
    return;
  }
  {
    const QSignalBlocker b1(depth_spatial_), b2(depth_delta_), b3(depth_passes_),
      b4(depth_temporal_);
    depth_spatial_->setChecked(v["depth_spatial_filter"] > 0.5);
    depth_delta_->setValue(static_cast<int>(v["depth_smooth_delta_mm"]));
    depth_passes_->setValue(static_cast<int>(v["depth_spatial_passes"]));
    depth_temporal_->setChecked(v["depth_temporal_filter"] > 0.5);
  }
  depth_filter_loaded_ = true;
  depth_spatial_->setEnabled(true);
  depth_temporal_->setEnabled(true);
  depth_delta_->setEnabled(depth_spatial_->isChecked());
  depth_passes_->setEnabled(depth_spatial_->isChecked());
}

void ControlPanel::refreshDepth()
{
  if (!depth_pick_) {return;}
  refreshDepthFilters();
  std::string target, next, thick_js;
  QImage img;
  bool fresh = false;
  double age = -1.0, thick_age = -1.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = rclcpp::Clock(RCL_STEADY_TIME).now();
    target = pick_target_;
    next = next_pick_;
    thick_js = thickness_status_;
    if (thickness_time_.nanoseconds()) {thick_age = (now - thickness_time_).seconds();}
    if (depth_show_chosen_) {
      fresh = depth_chosen_fresh_;
      depth_chosen_fresh_ = false;
      if (fresh) {img = depth_chosen_;}
      if (depth_chosen_time_.nanoseconds()) {age = (now - depth_chosen_time_).seconds();}
    } else {
      fresh = depth_live_fresh_;
      depth_live_fresh_ = false;
      if (fresh) {img = depth_live_;}
      if (depth_live_time_.nanoseconds()) {age = (now - depth_live_time_).seconds();}
    }
  }

  // ---- banner: the chosen part, or the next one with no pick under way ----
  const bool chosen_active = value(target, "active") == "true";
  if (!chosen_active && value(next, "active") == "true") {
    const std::string label = value(next, "label");
    QString where;
    try {
      where = QString(" &nbsp; at (%1, %2) mm in %3")
        .arg(std::stod(value(next, "x")) * 1000.0, 0, 'f', 0)
        .arg(std::stod(value(next, "y")) * 1000.0, 0, 'f', 0)
        .arg(QString::fromStdString(value(next, "frame")));
    } catch (const std::exception &) {}
    depth_pick_->setText(
      QString("Next pick (nearest the robot): <b>%1</b> &nbsp;-&nbsp; %2%3")
      .arg(typeName(label)).arg(thicknessText(label, value(next, "thickness_mm"))).arg(where));
    depth_pick_->setStyleSheet("padding:4px; background:#f7e6f7; border:2px dashed #c000c0;");
  } else if (target.empty()) {
    depth_pick_->setText(
      "No part chosen yet (Start, or Test parts: sort one / pick + put back)");
    depth_pick_->setStyleSheet("padding:4px; background:#e0e0e0;");
  } else {
    const std::string label = value(target, "label");
    const bool active = value(target, "active") == "true";
    const std::string status = value(target, "status");
    QString where;
    try {
      const double x = std::stod(value(target, "x")) * 1000.0;
      const double y = std::stod(value(target, "y")) * 1000.0;
      where = QString(" &nbsp; at (%1, %2) mm in %3").arg(x, 0, 'f', 0).arg(y, 0, 'f', 0)
        .arg(QString::fromStdString(value(target, "frame")));
    } catch (const std::exception &) {}
    depth_pick_->setText(
      QString("%1 <b>%2</b> &nbsp;-&nbsp; %3%4")
      .arg(active ? "Chosen to pick:" : "Last chosen:")
      .arg(typeName(label))
      .arg(thicknessText(label, value(target, "thickness_mm")))
      .arg(where + (active ? QString() :
      QString(" &nbsp; (%1)").arg(QString::fromStdString(status)))));
    depth_pick_->setStyleSheet(active ?
      "padding:4px; background:#f3d1f3; border:2px solid #c000c0;" :
      "padding:4px; background:#e0e0e0;");
  }

  if (!depth_tab_open_) {return;}

  // ---- picture ----
  if (fresh && depth_view_->width() > 10) {
    depth_view_->setPixmap(QPixmap::fromImage(img).scaled(
        depth_view_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
  } else if (age < 0.0) {
    depth_view_->setPixmap(QPixmap());
    depth_view_->setText(depth_show_chosen_ ?
      "No picture of a chosen part yet: it is taken the first time the detector finds the "
      "part the task manager chose in its depth picture" :
      QString("no depth picture yet (%1)\nIs the fastener detector running? It draws this "
      "while the tab is open").arg(LIVE_TOPIC));
  }
  if (depth_show_chosen_) {
    depth_info_->setText(age < 0 ? "" : "picture from when the part was chosen");
  } else {
    depth_info_->setText(age < 0 ? "" : (age > 3.0 ?
      QString("picture %1 s old (the detector checks every few frames; is camera 1 "
      "running?)").arg(age, 0, 'f', 0) : "picture live"));
  }

  // ---- does the depth arrive? ----
  if (thick_age < 0.0) {
    depth_source_->setText(
      "Thickness checks: none yet (they run when camera 1 sees a washer or a nut, with the "
      "detector's depth_source set)");
    depth_source_->setStyleSheet("");
  } else {
    const std::string d = value(thick_js, "depth");
    const bool ok = d == "ok";
    depth_source_->setText(QString("Thickness check %1 s ago: %2")
      .arg(thick_age, 0, 'f', 0)
      .arg(ok ? "depth OK" : "NO DEPTH - " + QString::fromStdString(d)));
    depth_source_->setStyleSheet(ok ? "color:#2e7d32;" : "color:#c62828;");
  }
}

}  // namespace c2_control_panel
