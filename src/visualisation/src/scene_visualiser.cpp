#include <atomic>
#include <chrono>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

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
      "/magnet_strength",
      rclcpp::QoS(10),
      std::bind(
        &SceneVisualiser::magnet_strength_callback,
        this,
        std::placeholders::_1));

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
  rclcpp::TimerBase::SharedPtr timer_;

  // Stores the most recently received magnet strength, with default as 0
  std::atomic<float> magnet_strength_{0.0F};

  // Updates the stored magnet strength
  void magnet_strength_callback(const std_msgs::msg::Float32::SharedPtr message)
  {
    magnet_strength_.store(message->data);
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

    // Defines the mesh pose.
    mesh_marker.pose.position.x = 0.0;
    mesh_marker.pose.position.y = 0.0;
    mesh_marker.pose.position.z = 0.0;

    mesh_marker.pose.orientation.x = 1.0;
    mesh_marker.pose.orientation.y = 0.0;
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
    value_marker.pose.position.x = -0.09;
    value_marker.pose.position.y = 0.0;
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