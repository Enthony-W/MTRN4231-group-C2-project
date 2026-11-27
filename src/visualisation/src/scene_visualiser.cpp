#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/static_transform_broadcaster.h"

#include "bin_rack_description/bin_rack_scene.hpp"

// Defines safety plane visualisation properties
constexpr double VISUAL_XY_EXTENT{1.0};
constexpr double VISUAL_XY_PLANE_OFFSET{0.3};
constexpr double VISUAL_Z_MIN{-0.75};
constexpr double VISUAL_Z_MAX{1.25};
constexpr double VISUAL_SAFETY_MARGIN{0.0};
constexpr double VISUAL_BASE_OPENING{0.10};

class SceneVisualiser : public rclcpp::Node
{
public:
  SceneVisualiser() : Node("scene_visualiser")
  {
    marker_publisher_ = create_publisher<
      visualization_msgs::msg::MarkerArray>(
        "/scene_visualiser/markers", 10);

    // Subscribes to the latest acknowledged magnet strength
    magnet_strength_subscriber_ = create_subscription<std_msgs::msg::Float32>(
      "/magnet_strength", rclcpp::QoS(10),
      std::bind(&SceneVisualiser::magnet_strength_callback, this, std::placeholders::_1));

    // Subscribes to the latest detected tray pose
    tray_pose_subscriber_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/tray_pose", rclcpp::QoS(10),
      std::bind(&SceneVisualiser::tray_pose_callback, this, std::placeholders::_1));

    // Subscribes to the latest detected storage bin rack pose
    storage_bin_pose_subscriber_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/storage_bin_rack_pose", rclcpp::QoS(10),
        std::bind(&SceneVisualiser::storage_bin_pose_callback, this, std::placeholders::_1));

    // ---- Storage bin rack: placement, bin frames and labels ----
    // The rack drawn above (storage_bin_assembly.obj) and the rack frame used
    // for the bins (bin_rack_description, origin at the base-plate centre,
    // +y towards the openings) are the same Fusion model: the OBJ frame is the
    // bin_rack frame turned 180 deg about z and moved (-0.17, -0.1324) m.
    // cell_layout.yaml gives the bin_rack frame in base; with publish_rack_pose
    // this node publishes /storage_bin_rack_pose (OBJ frame) from it, which
    // the manipulator also uses for collision. Set publish_rack_pose false
    // once something else (a camera) publishes the rack pose.
    rack_.x = declare_parameter("rack_x", -0.55);
    rack_.y = declare_parameter("rack_y", -0.08);
    rack_.z = declare_parameter("rack_z", 0.0);
    rack_.yaw = declare_parameter("rack_yaw", -1.5707963);
    base_frame_ = declare_parameter("base_frame", std::string("base"));
    publish_rack_pose_ = declare_parameter("publish_rack_pose", true);
    // Where parts are placed (bin_N_place frames). Default: every bin, on
    // every row, through its front slot at the same angle (tool along the
    // bin axis, 10 deg below horizontal; bin_rack_scene.hpp). place_roll
    // turns the tool about that axis (rad) if the attachment hits the rack.
    // top_row_from_above: true = drop into the open top-row bins from above
    // instead (tool straight down, magnet face top_bin_drop_z high).
    // 90 deg: with the attachment's 90 deg turn (URDF) this is the roll that
    // fits every slot (collision-checked against the rack mesh)
    place_roll_ = declare_parameter("place_roll", 1.5707963);
    // How far short of the slot target (12 mm inside the slot) the magnet
    // stops, in m. 0 = full depth (~2 mm clearance at place_roll 90 deg);
    // 0.012-0.016 = at the slot mouth, 5-8 mm clearance (parts slide in);
    // negative = further in than the slot target (cell_layout.yaml: -0.010)
    place_pullback_ = declare_parameter("place_pullback", 0.0);
    top_from_above_ = declare_parameter("top_row_from_above", false);
    drop_z_ = declare_parameter("top_bin_drop_z", 0.40);
    drop_y_ = declare_parameter("top_bin_drop_y", 0.055);   // bin centre, rack frame
    labels_ = declare_parameter(
      "bin_labels", std::vector<std::string>(bin_rack::kNumBins, ""));
    labels_.resize(bin_rack::kNumBins, "");
    from_tag_.assign(bin_rack::kNumBins, false);

    // Bin ArUco markers: which marker id each fastener type follows (control
    // panel, Bins tab). Start-up values here; once the operator changes them
    // they are saved to marker_file and that file wins on the next start
    for (size_t k = 0; k < kTypes.size(); ++k) {
      marker_of_[kTypes[k]] = static_cast<int>(
        declare_parameter("marker_" + kTypes[k], static_cast<int64_t>(20 + k)));
    }
    marker_file_ = declare_parameter("marker_file", std::string("~/.ros/c2_bin_markers.yaml"));
    load_marker_file();

    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    publish_bin_frames();

    // place_pullback can be changed while running (control panel, Tuning tab):
    // the bin_N_place frames are sent again and the task manager uses them
    // from the next place (it looks the frame up for every place)
    param_callback_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() != "place_pullback") {continue;}
          if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
            result.successful = false;
            result.reason = "place_pullback must be a number in m (e.g. -0.010)";
            return result;
          }
          const double v = p.as_double();
          if (v < kMinPullback || v > kMaxPullback) {
            result.successful = false;
            result.reason = "place_pullback must be between " + std::to_string(kMinPullback) +
              " and " + std::to_string(kMaxPullback) + " m";
            return result;
          }
          place_pullback_ = v;
          publish_bin_frames();
          RCLCPP_INFO(get_logger(), "place_pullback = %.4f m: bin place frames updated", v);
        }
        return result;
      });

    rack_pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/storage_bin_rack_pose", 10);
    rack_timer_ = create_wall_timer(
      std::chrono::milliseconds(1000), std::bind(&SceneVisualiser::publish_rack_pose, this));
    if (publish_rack_pose_) {
      publish_rack_pose();
    }

    // Which fastener type each bin holds: cell_layout.yaml until the bins'
    // markers are read (/cell/bin_markers from bin_tag_detector), then each
    // type goes to the bin carrying its marker. Latched
    labels_publisher_ = create_publisher<std_msgs::msg::String>(
      "/cell/bin_labels", rclcpp::QoS(1).transient_local());
    marker_types_publisher_ = create_publisher<std_msgs::msg::String>(
      "/cell/bin_marker_types", rclcpp::QoS(1).transient_local());
    publish_labels();
    publish_marker_types();
    // Rack found by the overhead camera (tray_localiser, same ArUco system as
    // the tray): bin_rack frame in base. Replaces cell_layout.yaml's
    // placement; the bin frames and /storage_bin_rack_pose (collision) follow
    located_rack_subscriber_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/bin_rack_pose", rclcpp::QoS(1).transient_local(),
      std::bind(&SceneVisualiser::located_rack_callback, this, std::placeholders::_1));

    // Operator: which marker each type follows (control panel "Bins" tab),
    // JSON {"hex_screw": 20, "hex_bolt": 21, "washer": 22}
    set_markers_subscriber_ = create_subscription<std_msgs::msg::String>(
      "/cell/set_bin_markers", 10,
      std::bind(&SceneVisualiser::set_bin_markers_callback, this, std::placeholders::_1));

    // Bin scan: JSON {"bin_0": 22, "bin_2": 20, ...} = marker seen in each slot
    bin_markers_subscriber_ = create_subscription<std_msgs::msg::String>(
      "/cell/bin_markers", rclcpp::QoS(1).transient_local(),
      std::bind(&SceneVisualiser::bin_markers_callback, this, std::placeholders::_1));

    // Fasteners camera 1 sees on the tray (tray frame), and the one the
    // magnet is holding (task_manager), so RViz shows the parts the arm handles
    // Tray floor above the tray frame (= table): unsorted_tray.obj's floor is 5.5 mm thick
    tray_floor_z_ = declare_parameter("tray_floor_z", 0.0055);
    // Default: the detections the task manager last read (DETECTING /
    // VERIFYING, arm settled over the tray), latched and held until the next
    // read - so the parts don't flicker while the arm moves or covers the tray.
    // /fastener_detector/pieces = the live detector instead (gone after 3 s)
    const auto pieces_topic =
      declare_parameter<std::string>("pieces_topic", "/task_manager/tray_pieces");
    pieces_frozen_ = pieces_topic.rfind("/task_manager/", 0) == 0;
    pieces_subscriber_ = create_subscription<vision_msgs::msg::Detection3DArray>(
      pieces_topic,
      pieces_frozen_ ? rclcpp::QoS(1).transient_local() : rclcpp::QoS(10),
      [this](vision_msgs::msg::Detection3DArray::SharedPtr m) {
        std::lock_guard<std::mutex> lock(parts_mutex_);
        pieces_ = m;
        pieces_time_ = now();
      });
    held_subscriber_ = create_subscription<std_msgs::msg::String>(
      "/task_manager/held", rclcpp::QoS(1).transient_local(),
      [this](std_msgs::msg::String::SharedPtr m) {
        std::lock_guard<std::mutex> lock(parts_mutex_);
        held_ = m->data;
      });

    // Publishes visualisation markers at 10 Hz
    timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&SceneVisualiser::publish_markers, this));

    RCLCPP_INFO(
      get_logger(), "Scene visualiser initialised");
  }

private:
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr pieces_subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr held_subscriber_;
  std::mutex parts_mutex_;
  vision_msgs::msg::Detection3DArray::SharedPtr pieces_;   // parts_mutex_
  rclcpp::Time pieces_time_{0, 0, RCL_ROS_TIME};          // parts_mutex_
  std::string held_;                                       // parts_mutex_
  int drawn_pieces_{0};
  bool pieces_frozen_{true};   // held task manager reads: no 3 s timeout
  double tray_floor_z_{0.0055};

  // One fastener as a small coloured shape: screw = long bar along its
  // detected angle, hex_bolt (nut) = short fat cylinder, washer = thin disc
  static void part_shape(const std::string & type, visualization_msgs::msg::Marker & m)
  {
    m.color.a = 1.0;
    if (type == "hex_screw") {
      m.type = visualization_msgs::msg::Marker::CUBE;
      m.scale.x = 0.025; m.scale.y = 0.005; m.scale.z = 0.005;
      m.color.r = 0.2F; m.color.g = 0.4F; m.color.b = 1.0F;
    } else if (type == "hex_bolt") {
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.scale.x = 0.010; m.scale.y = 0.010; m.scale.z = 0.005;
      m.color.r = 1.0F; m.color.g = 0.55F; m.color.b = 0.0F;
    } else if (type == "washer") {
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.scale.x = 0.012; m.scale.y = 0.012; m.scale.z = 0.002;
      m.color.r = 0.1F; m.color.g = 0.8F; m.color.b = 0.3F;
    } else {
      m.type = visualization_msgs::msg::Marker::SPHERE;
      m.scale.x = 0.008; m.scale.y = 0.008; m.scale.z = 0.008;
      m.color.r = 0.8F; m.color.g = 0.8F; m.color.b = 0.8F;
    }
  }

  void add_part_markers(visualization_msgs::msg::MarkerArray & marker_array)
  {
    vision_msgs::msg::Detection3DArray::SharedPtr pieces;
    std::string held;
    bool fresh;
    {
      std::lock_guard<std::mutex> lock(parts_mutex_);
      pieces = pieces_;
      held = held_;
      fresh = pieces_ && (pieces_frozen_ || (now() - pieces_time_).seconds() < 3.0);
    }

    // Parts on the tray (live topic: gone after 3 s without camera 1)
    int n = 0;
    if (fresh) {
      for (const auto & d : pieces->detections) {
        if (d.results.empty()) {continue;}
        visualization_msgs::msg::Marker m;
        m.header.frame_id = pieces->header.frame_id;
        m.header.stamp = rclcpp::Time(0);
        m.ns = "fasteners";
        m.id = n++;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose = d.results[0].pose.pose;
        part_shape(d.results[0].hypothesis.class_id, m);
        m.pose.position.z = tray_floor_z_ + m.scale.z / 2.0;
        marker_array.markers.push_back(m);
      }
    }
    for (int i = n; i < drawn_pieces_; ++i) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "base";
      m.ns = "fasteners";
      m.id = i;
      m.action = visualization_msgs::msg::Marker::DELETE;
      marker_array.markers.push_back(m);
    }
    drawn_pieces_ = n;

    // The part on the magnet, from leaving the tray until it is placed
    visualization_msgs::msg::Marker h;
    h.header.frame_id = "magnet_tip";
    h.header.stamp = rclcpp::Time(0);
    h.ns = "held_fastener";
    h.id = 0;
    if (held.empty()) {
      h.action = visualization_msgs::msg::Marker::DELETE;
    } else {
      h.action = visualization_msgs::msg::Marker::ADD;
      part_shape(held, h);
      h.pose.orientation.w = 1.0;
      h.pose.position.z = h.scale.z / 2.0;   // just past the magnet face
    }
    marker_array.markers.push_back(h);
  }
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr magnet_strength_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr tray_pose_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr storage_bin_pose_subscriber_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Stores the latest detected tray pose, if it exists
  geometry_msgs::msg::PoseStamped tray_pose_;
  bool has_tray_pose_{false};

  // Stores the latest detected storage bin rack pose, if it exists
  geometry_msgs::msg::PoseStamped storage_bin_pose_;
  bool has_storage_bin_pose_{false};

  // Storage bin rack placement (bin_rack frame in base), bin labels and TF
  bin_rack::RackPlacement rack_;
  double drop_z_{0.40};
  double place_pullback_{0.0};
  // place_pullback limits (m): further in than 25 mm past the slot target, or
  // more than 50 mm short of it, is refused
  static constexpr double kMinPullback{-0.025};
  static constexpr double kMaxPullback{0.050};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_;
  double place_roll_{1.5707963};
  bool top_from_above_{false};
  double drop_y_{0.055};
  std::string base_frame_;
  bool publish_rack_pose_{true};
  std::vector<std::string> labels_;
  std::vector<bool> from_tag_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr rack_pose_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr labels_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr marker_types_publisher_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr bin_markers_subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr set_markers_subscriber_;
  inline static const std::vector<std::string> kTypes{"hex_screw", "hex_bolt", "washer"};
  std::map<std::string, int> marker_of_;               // type -> marker id (-1 = none)
  std::vector<int> bin_marker_ = std::vector<int>(bin_rack::kNumBins, -1);   // last scan
  bool have_scan_{false};
  std::string marker_file_;

  void set_bin_markers_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    static const std::regex entry("\"([A-Za-z_]+)\"\\s*:\\s*(-?\\d+)");
    auto next = marker_of_;
    for (std::sregex_iterator it(msg->data.begin(), msg->data.end(), entry), end;
      it != end; ++it)
    {
      const std::string type = (*it)[1].str();
      if (next.count(type) == 0) {
        RCLCPP_WARN(get_logger(), "Unknown fastener type '%s' in /cell/set_bin_markers", type.c_str());
        continue;
      }
      next[type] = std::stoi((*it)[2].str());
    }
    std::map<int, std::string> seen;
    for (const auto & [type, id] : next) {
      if (id < 0) {continue;}
      if (seen.count(id)) {
        RCLCPP_ERROR(
          get_logger(), "Markers NOT changed: %s and %s both set to marker %d",
          seen[id].c_str(), type.c_str(), id);
        publish_marker_types();   // the panel shows what is still in use
        return;
      }
      seen[id] = type;
    }
    marker_of_ = next;
    RCLCPP_INFO(get_logger(), "Operator: bin markers %s", marker_json().c_str());
    save_marker_file();
    publish_marker_types();
    relabel_from_markers();
  }

  // {"bin_0": 22, "bin_2": 20}: the marker in each slot, from the last scan
  void bin_markers_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    static const std::regex entry("\"bin_(\\d+)\"\\s*:\\s*(\\d+)");
    bin_marker_.assign(bin_rack::kNumBins, -1);
    for (std::sregex_iterator it(msg->data.begin(), msg->data.end(), entry), end;
      it != end; ++it)
    {
      const int i = std::stoi((*it)[1].str());
      if (i >= 0 && i < bin_rack::kNumBins) {
        bin_marker_[i] = std::stoi((*it)[2].str());
      }
    }
    have_scan_ = true;
    RCLCPP_INFO(get_logger(), "Bin markers read: %s", msg->data.c_str());
    relabel_from_markers();
  }

  // After a scan: each type goes to the bin carrying its marker; bins with
  // no marker of a type are empty. Before any scan cell_layout.yaml stands
  void relabel_from_markers()
  {
    if (!have_scan_) {
      return;
    }
    for (int i = 0; i < bin_rack::kNumBins; ++i) {
      labels_[i].clear();
      from_tag_[i] = false;
      for (const auto & [type, id] : marker_of_) {
        if (id >= 0 && bin_marker_[i] == id) {
          labels_[i] = type;
          from_tag_[i] = true;
        }
      }
    }
    for (const auto & [type, id] : marker_of_) {
      bool found = false;
      for (const auto & l : labels_) {found = found || l == type;}
      if (!found) {
        RCLCPP_WARN(get_logger(), "No bin with marker %d (%s) in the last scan", id, type.c_str());
      }
    }
    publish_labels();
  }

  std::string marker_json() const
  {
    std::string json = "{";
    for (const auto & type : kTypes) {
      if (json.size() > 1) {json += ", ";}
      json += "\"" + type + "\": " + std::to_string(marker_of_.at(type));
    }
    return json + "}";
  }

  void publish_marker_types()
  {
    std_msgs::msg::String msg;
    msg.data = marker_json();
    marker_types_publisher_->publish(msg);
  }

  std::string marker_path() const
  {
    std::string p = marker_file_;
    if (!p.empty() && p[0] == '~') {
      const char * home = std::getenv("HOME");
      p = std::string(home ? home : "") + p.substr(1);
    }
    return p;
  }

  // marker_file: one "type: id" line per fastener type
  void load_marker_file()
  {
    if (marker_file_.empty()) {return;}
    std::ifstream in(marker_path());
    if (!in) {
      RCLCPP_INFO(
        get_logger(), "No %s yet: bin markers from cell_layout.yaml %s",
        marker_path().c_str(), marker_json().c_str());
      return;
    }
    static const std::regex line_re("^\\s*([A-Za-z_]+)\\s*:\\s*(-?\\d+)");
    std::string line;
    while (std::getline(in, line)) {
      std::smatch m;
      if (std::regex_search(line, m, line_re) && marker_of_.count(m[1].str())) {
        marker_of_[m[1].str()] = std::stoi(m[2].str());
      }
    }
    RCLCPP_INFO(
      get_logger(), "Bin markers from %s: %s", marker_path().c_str(), marker_json().c_str());
  }

  void save_marker_file()
  {
    if (marker_file_.empty()) {return;}
    const std::string path = marker_path();
    try {
      std::filesystem::create_directories(std::filesystem::path(path).parent_path());
    } catch (const std::exception &) {
    }
    std::ofstream out(path);
    if (!out) {
      RCLCPP_ERROR(get_logger(), "Could not save the bin markers to %s", path.c_str());
      return;
    }
    out << "# Bin ArUco marker each fastener type follows (C2 control panel, Bins tab)\n";
    for (const auto & type : kTypes) {
      out << type << ": " << marker_of_.at(type) << "\n";
    }
  }

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr located_rack_subscriber_;

  // bin_rack pose from the overhead camera -> rack placement
  void located_rack_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (msg->header.frame_id != base_frame_) {
      RCLCPP_WARN(
        get_logger(), "Ignoring /bin_rack_pose in '%s' (expected '%s')",
        msg->header.frame_id.c_str(), base_frame_.c_str());
      return;
    }
    const auto & q = msg->pose.orientation;
    rack_.x = msg->pose.position.x;
    rack_.y = msg->pose.position.y;
    rack_.z = msg->pose.position.z;
    rack_.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    publish_rack_pose_ = true;   // the located pose now drives the rack
    RCLCPP_INFO(
      get_logger(), "Rack located by the overhead camera: (%.3f, %.3f) yaw %.1f deg",
      rack_.x, rack_.y, rack_.yaw * 180.0 / M_PI);
    publish_bin_frames();        // bin_N_place orientation depends on the yaw
    publish_rack_pose();
  }
  rclcpp::TimerBase::SharedPtr rack_timer_;

  static std::string bin_frame(int i) {return "bin_" + std::to_string(i);}

  /// The text shown over a bin in RViz. The labels themselves keep the
  /// detector's names: "hex_screw" is bolts, "hex_bolt" is nuts.
  static std::string bin_text(const std::string & type)
  {
    if (type == "hex_screw") {return "Bolts";}
    if (type == "hex_bolt") {return "Nuts";}
    if (type == "washer") {return "Washers";}
    return type;
  }

  // bin_rack frame expressed in the OBJ (storage_bin_assembly) frame
  static tf2::Transform rack_in_obj()
  {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, M_PI);
    return tf2::Transform(q, tf2::Vector3(-0.17, -0.1324, 0.0));
  }

  // Publishes /storage_bin_rack_pose (OBJ frame) from cell_layout.yaml
  void publish_rack_pose()
  {
    if (!publish_rack_pose_) {
      return;
    }
    const tf2::Transform obj = bin_rack::rack_tf(rack_) * rack_in_obj().inverse();
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = now();
    pose.header.frame_id = base_frame_;
    pose.pose.position.x = obj.getOrigin().x();
    pose.pose.position.y = obj.getOrigin().y();
    pose.pose.position.z = obj.getOrigin().z();
    pose.pose.orientation.x = obj.getRotation().x();
    pose.pose.orientation.y = obj.getRotation().y();
    pose.pose.orientation.z = obj.getRotation().z();
    pose.pose.orientation.w = obj.getRotation().w();
    rack_pose_publisher_->publish(pose);
  }

  // bin_rack -> bin_i: insertion target of each bin through its front slot
  // (fixed, from the CAD), and bin_rack -> bin_i_place: where task_manager
  // places a part (identity pose in it; MOVE_PLACE comes in along its z).
  // Default: bin_i turned by place_roll about the insertion axis, the same
  // angled approach for every bin and row. With top_row_from_above the top
  // row is instead entered from above, tool straight down.
  void publish_bin_frames()
  {
    std::vector<geometry_msgs::msg::TransformStamped> tfs;
    const bin_rack::RackPlacement identity{};
    tf2::Quaternion down;
    down.setRPY(M_PI, 0.0, -rack_.yaw);
    down.normalize();
    for (int i = 0; i < bin_rack::kNumBins; ++i) {
      const auto target = bin_rack::bin_target(i, identity, "bin_rack");
      geometry_msgs::msg::TransformStamped b;
      b.header.stamp = now();
      b.header.frame_id = "bin_rack";
      b.child_frame_id = bin_frame(i);
      b.transform.translation.x = target.pose.position.x;
      b.transform.translation.y = target.pose.position.y;
      b.transform.translation.z = target.pose.position.z;
      b.transform.rotation = target.pose.orientation;
      tfs.push_back(b);

      geometry_msgs::msg::TransformStamped p = b;
      p.child_frame_id = bin_frame(i) + "_place";
      tf2::Quaternion qi(target.pose.orientation.x, target.pose.orientation.y,
        target.pose.orientation.z, target.pose.orientation.w);
      tf2::Quaternion roll;
      roll.setRPY(0.0, 0.0, place_roll_);
      qi = qi * roll;
      qi.normalize();
      p.transform.rotation.x = qi.x();
      p.transform.rotation.y = qi.y();
      p.transform.rotation.z = qi.z();
      p.transform.rotation.w = qi.w();
      if (place_pullback_ != 0.0) {
        // stop short of the slot target, back along the insertion axis (z)
        const tf2::Vector3 back = tf2::quatRotate(qi, tf2::Vector3(0.0, 0.0, -place_pullback_));
        p.transform.translation.x += back.x();
        p.transform.translation.y += back.y();
        p.transform.translation.z += back.z();
      }
      if (top_from_above_ && i < 3) {
        p.transform.translation.x = bin_rack::kOpening[i][0];
        p.transform.translation.y = drop_y_;
        p.transform.translation.z = drop_z_;
        p.transform.rotation.x = down.x();
        p.transform.rotation.y = down.y();
        p.transform.rotation.z = down.z();
        p.transform.rotation.w = down.w();
      }
      tfs.push_back(p);
    }
    static_broadcaster_->sendTransform(tfs);
  }

  // base -> bin_rack, from the rack pose (follows the rack if it moves)
  void broadcast_rack_frame(const geometry_msgs::msg::PoseStamped & obj_pose)
  {
    const auto & p = obj_pose.pose;
    const tf2::Transform obj(
      tf2::Quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
      tf2::Vector3(p.position.x, p.position.y, p.position.z));
    const tf2::Transform rack = obj * rack_in_obj();
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = now();
    t.header.frame_id = obj_pose.header.frame_id;
    t.child_frame_id = "bin_rack";
    t.transform.translation.x = rack.getOrigin().x();
    t.transform.translation.y = rack.getOrigin().y();
    t.transform.translation.z = rack.getOrigin().z();
    t.transform.rotation.x = rack.getRotation().x();
    t.transform.rotation.y = rack.getRotation().y();
    t.transform.rotation.z = rack.getRotation().z();
    t.transform.rotation.w = rack.getRotation().w();
    tf_broadcaster_->sendTransform(t);
  }

  void publish_labels()
  {
    std::string json = "{";
    for (int i = 0; i < bin_rack::kNumBins; ++i) {
      json += "\"" + bin_frame(i) + "\": \"" + labels_[i] + "\"";
      json += (i + 1 < bin_rack::kNumBins) ? ", " : "}";
    }
    std_msgs::msg::String msg;
    msg.data = json;
    labels_publisher_->publish(msg);
  }


  // Stores the most recently received magnet strength, with default as 0
  std::atomic<float> magnet_strength_{0.0F};

  // Updates the stored magnet strength
  void magnet_strength_callback(const std_msgs::msg::Float32::SharedPtr message)
  {
    magnet_strength_.store(message->data);
  }

  // Updates the stored tray pose
  void tray_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    tray_pose_ = *message;
    has_tray_pose_ = true;

    RCLCPP_INFO(
      get_logger(),
      "Received tray pose: x=%.3f, y=%.3f, z=%.3f",
      tray_pose_.pose.position.x,
      tray_pose_.pose.position.y,
      tray_pose_.pose.position.z);
  }

  // Updates the stored storage bin rack pose
  void storage_bin_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    storage_bin_pose_ = *message;
    has_storage_bin_pose_ = true;
    broadcast_rack_frame(storage_bin_pose_);

    RCLCPP_DEBUG(
      get_logger(),
      "Received storage bin rack pose: x=%.3f, y=%.3f, z=%.3f",
      storage_bin_pose_.pose.position.x,
      storage_bin_pose_.pose.position.y,
      storage_bin_pose_.pose.position.z);
  }

  // Creates a mesh marker using a supplied pose and mesh resource for OBJ files
  visualization_msgs::msg::Marker make_obj_mesh_marker(
    const std::string & name_space,
    int id,
    const std::string & mesh_resource,
    const geometry_msgs::msg::PoseStamped & pose,
    double scale)
  {
    visualization_msgs::msg::Marker marker;

    // Uses the coordinate frame provided with the pose
    marker.header.frame_id = pose.header.frame_id;
    marker.header.stamp = rclcpp::Time(0);

    // Sets marker identification
    marker.ns = name_space;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    marker.action = visualization_msgs::msg::Marker::ADD;

    // Applies the supplied position and orientation
    marker.pose = pose.pose;

    // Defines mesh resource
    marker.mesh_resource = mesh_resource;

    // Uses embedded material colours from the OBJ/MTL files
    marker.mesh_use_embedded_materials = true;

    // White colour preserves the embedded material colours
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 1.0;

    // Defines mesh scale
    marker.scale.x = scale;
    marker.scale.y = scale;
    marker.scale.z = scale;

    return marker;
  }

  void publish_markers()
  {
    visualization_msgs::msg::MarkerArray marker_array;

    const float strength = magnet_strength_.load();
    const bool magnet_on = strength > 0.0F;

    // Defines common properties for the tool attachment meshes
    visualization_msgs::msg::Marker mesh_marker;

    mesh_marker.header.frame_id = "tool0";
    mesh_marker.header.stamp.sec = 0;
    mesh_marker.header.stamp.nanosec = 0;

    mesh_marker.ns = "tool_attachment";
    mesh_marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
    mesh_marker.action = visualization_msgs::msg::Marker::ADD;

    // Defines the mesh pose
    mesh_marker.pose.position.x = 0.0;
    mesh_marker.pose.position.y = 0.0;
    mesh_marker.pose.position.z = 0.0;

    mesh_marker.pose.orientation.x = -std::sin(M_PI / 4);
    mesh_marker.pose.orientation.y = -std::cos(M_PI / 4);
    mesh_marker.pose.orientation.z = 0.0;
    mesh_marker.pose.orientation.w = 0.0;

    // Defines the mesh scale, converting from mm to m
    mesh_marker.scale.x = 0.001;
    mesh_marker.scale.y = 0.001;
    mesh_marker.scale.z = 0.001;

    // Sets custom attachment colour according to magnet state
    mesh_marker.mesh_use_embedded_materials = false;
    mesh_marker.color.a = 1.0;

    mesh_marker.id = 0;
    mesh_marker.mesh_resource = "package://visualisation/meshes/custom_attachment.stl";

    if (magnet_on) {
      mesh_marker.color.r = 1.0;
      mesh_marker.color.g = 1.0;
      mesh_marker.color.b = 0.0;
    } else {
      mesh_marker.color.r = 0.7;
      mesh_marker.color.g = 0.7;
      mesh_marker.color.b = 0.7;
    }

    marker_array.markers.push_back(mesh_marker);

    // Adds the universal attachment mesh, which always remains grey
    mesh_marker.id = 1;
    mesh_marker.mesh_resource = "package://visualisation/meshes/universal_attachment.stl";

    mesh_marker.color.r = 0.7;
    mesh_marker.color.g = 0.7;
    mesh_marker.color.b = 0.7;

    marker_array.markers.push_back(mesh_marker);

    // Creates a text annotation displaying magnet strength
    visualization_msgs::msg::Marker value_marker;

    value_marker.header.frame_id = "tool0";
    value_marker.header.stamp = rclcpp::Time(0);

    value_marker.ns = "magnet_status";
    value_marker.id = 3;
    value_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    value_marker.action = visualization_msgs::msg::Marker::ADD;

    // Annotation position relative to tool0
    value_marker.pose.position.x = 0.0;
    value_marker.pose.position.y = -0.09;
    value_marker.pose.position.z = -0.02;
    value_marker.pose.orientation.w = 1.0;

    // Text appearance
    value_marker.scale.z = 0.04;
    value_marker.color.r = 0.0;
    value_marker.color.g = 0.0;
    value_marker.color.b = 0.0;
    value_marker.color.a = 1.0;

    // Formats magnet strength to one decimal place
    std::ostringstream strength_text;
    strength_text << std::fixed << std::setprecision(0) << strength;
    value_marker.text = strength_text.str() + "%";

    marker_array.markers.push_back(value_marker);

    // Adds the unsorted tray mesh when a tray pose has been received
    if (has_tray_pose_) {
      marker_array.markers.push_back(
        make_obj_mesh_marker(
          "tray",
          0,
          "package://visualisation/meshes/unsorted_tray.obj",
          tray_pose_,
          0.001));
    }

    // Adds the storage bin assembly mesh when its pose has been received
    if (has_storage_bin_pose_) {
      marker_array.markers.push_back(
        make_obj_mesh_marker(
          "storage_bin",
          0,
          "package://visualisation/meshes/storage_bin_assembly.obj",
          storage_bin_pose_,
          0.001));

      // One label per bin: green = from its ArUco marker (bin scan), white =
      // from cell_layout.yaml, grey = empty
      for (int i = 0; i < bin_rack::kNumBins; ++i) {
        visualization_msgs::msg::Marker text;
        text.header.frame_id = "bin_rack";
        text.header.stamp = rclcpp::Time(0);
        text.ns = "bin_labels";
        text.id = i;
        text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text.action = visualization_msgs::msg::Marker::ADD;
        const auto & o = bin_rack::kOpening[i];
        text.pose.position.x = o[0];
        text.pose.position.y = o[1] + 0.06;   // just in front of the bin
        text.pose.position.z = o[2] - 0.015;
        text.pose.orientation.w = 1.0;
        text.scale.z = 0.018;
        const bool used = !labels_[i].empty();
        text.text = used ? bin_text(labels_[i]) : bin_frame(i);
        text.color.r = from_tag_[i] ? 0.0 : (used ? 1.0 : 0.6);
        text.color.g = used ? (from_tag_[i] ? 0.8 : 1.0) : 0.6;
        text.color.b = from_tag_[i] ? 0.0 : (used ? 1.0 : 0.6);
        text.color.a = 1.0;
        marker_array.markers.push_back(text);
      }
    }

    // Creates visualisation markers for the safety exclusion zones
    auto add_safety_box = [&](
      int id,
      double x_min, double x_max,
      double y_min, double y_max,
      double z_min, double z_max)
    {
      visualization_msgs::msg::Marker plane_marker;

      // Defines marker reference frame
      plane_marker.header.frame_id = "base";
      plane_marker.header.stamp = rclcpp::Time(0);

      // Sets marker identification
      plane_marker.ns = "safety_planes";
      plane_marker.id = id;
      plane_marker.type = visualization_msgs::msg::Marker::CUBE;
      plane_marker.action = visualization_msgs::msg::Marker::ADD;

      // Defines marker position
      plane_marker.pose.position.x = (x_min + x_max) / 2.0;
      plane_marker.pose.position.y = (y_min + y_max) / 2.0;
      plane_marker.pose.position.z = (z_min + z_max) / 2.0;

      // Defines marker orientation
      plane_marker.pose.orientation.x = 0.0;
      plane_marker.pose.orientation.y = 0.0;
      plane_marker.pose.orientation.z = 0.0;
      plane_marker.pose.orientation.w = 1.0;

      // Defines marker dimensions
      plane_marker.scale.x = x_max - x_min;
      plane_marker.scale.y = y_max - y_min;
      plane_marker.scale.z = z_max - z_min;

      // Defines appearance
      plane_marker.color.r = 0.0;
      plane_marker.color.g = 1.0;
      plane_marker.color.b = 0.0;
      plane_marker.color.a = 1.0;

      marker_array.markers.push_back(plane_marker);
    };

    // Defines exclusion region in positive X
    add_safety_box(
      10,
      VISUAL_XY_PLANE_OFFSET - VISUAL_SAFETY_MARGIN,
      VISUAL_XY_EXTENT,
      -VISUAL_XY_EXTENT,
      VISUAL_XY_EXTENT,
      VISUAL_Z_MIN,
      VISUAL_Z_MAX);

    // Defines exclusion region in positive Y
    add_safety_box(
      11,
      -VISUAL_XY_EXTENT,
      VISUAL_XY_EXTENT,
      VISUAL_XY_PLANE_OFFSET - VISUAL_SAFETY_MARGIN,
      VISUAL_XY_EXTENT,
      VISUAL_Z_MIN,
      VISUAL_Z_MAX);

    // Defines floor exclusion region north of the base opening
    add_safety_box(
      12,
      -VISUAL_XY_EXTENT,
      VISUAL_XY_EXTENT,
      VISUAL_BASE_OPENING,
      VISUAL_XY_EXTENT,
      VISUAL_Z_MIN,
      VISUAL_SAFETY_MARGIN);

    // Defines floor exclusion region south of the base opening
    add_safety_box(
      13,
      -VISUAL_XY_EXTENT,
      VISUAL_XY_EXTENT,
      -VISUAL_XY_EXTENT,
      -VISUAL_BASE_OPENING,
      VISUAL_Z_MIN,
      VISUAL_SAFETY_MARGIN);

    // Defines floor exclusion region west of the base opening
    add_safety_box(
      14,
      -VISUAL_XY_EXTENT,
      -VISUAL_BASE_OPENING,
      -VISUAL_BASE_OPENING,
      VISUAL_BASE_OPENING,
      VISUAL_Z_MIN,
      VISUAL_SAFETY_MARGIN);

    // Defines floor exclusion region east of the base opening
    add_safety_box(
      15,
      VISUAL_BASE_OPENING,
      VISUAL_XY_EXTENT,
      -VISUAL_BASE_OPENING,
      VISUAL_BASE_OPENING,
      VISUAL_Z_MIN,
      VISUAL_SAFETY_MARGIN);

    // Thin see-through walls on the robot's safety planes (x = 0.3 and
    // y = 0.3 in base, and the table top) so the cell stays visible; the
    // solid boxes above are hidden in the C2 control RViz view
    auto add_wall = [&](int id, double x_min, double x_max, double y_min, double y_max,
        double z_min, double z_max, float r, float g, float b, float a)
      {
        visualization_msgs::msg::Marker wall;
        wall.header.frame_id = "base";
        wall.header.stamp = rclcpp::Time(0);
        wall.ns = "safety_walls";
        wall.id = id;
        wall.type = visualization_msgs::msg::Marker::CUBE;
        wall.action = visualization_msgs::msg::Marker::ADD;
        wall.pose.position.x = (x_min + x_max) / 2.0;
        wall.pose.position.y = (y_min + y_max) / 2.0;
        wall.pose.position.z = (z_min + z_max) / 2.0;
        wall.pose.orientation.w = 1.0;
        wall.scale.x = x_max - x_min;
        wall.scale.y = y_max - y_min;
        wall.scale.z = z_max - z_min;
        wall.color.r = r;
        wall.color.g = g;
        wall.color.b = b;
        wall.color.a = a;
        marker_array.markers.push_back(wall);
      };
    const double p = VISUAL_XY_PLANE_OFFSET;
    const double e = VISUAL_XY_EXTENT;
    add_wall(0, p, p + 0.004, -e, p, 0.0, 1.0, 1.0F, 0.2F, 0.2F, 0.25F);      // x plane
    add_wall(1, -e, p, p, p + 0.004, 0.0, 1.0, 1.0F, 0.2F, 0.2F, 0.25F);      // y plane
    add_wall(2, -e, p, -e, p, -0.004, 0.0, 0.6F, 0.6F, 0.6F, 0.15F);         // table
    for (int i = 0; i < 2; ++i) {
      visualization_msgs::msg::Marker t;
      t.header.frame_id = "base";
      t.ns = "safety_walls";
      t.id = 10 + i;
      t.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      t.action = visualization_msgs::msg::Marker::ADD;
      t.pose.position.x = i == 0 ? p : -0.5;
      t.pose.position.y = i == 0 ? -0.5 : p;
      t.pose.position.z = 1.05;
      t.pose.orientation.w = 1.0;
      t.scale.z = 0.04;
      t.color.r = 1.0;
      t.color.g = 0.4;
      t.color.b = 0.4;
      t.color.a = 1.0;
      t.text = i == 0 ? "safety plane x = 0.3 m" : "safety plane y = 0.3 m";
      marker_array.markers.push_back(t);
    }

    // Publishes all visualisation markers
    add_part_markers(marker_array);
    marker_publisher_->publish(marker_array);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SceneVisualiser>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}