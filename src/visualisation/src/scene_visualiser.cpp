#include <atomic>
#include <chrono>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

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

    // Publishes visualisation markers at 10 Hz
    timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&SceneVisualiser::publish_markers, this));

    RCLCPP_INFO(
      get_logger(), "Scene visualiser initialised");
  }

private:
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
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

    RCLCPP_INFO(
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

    // Publishes all visualisation markers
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