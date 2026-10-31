#include <chrono>
#include <functional>
#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

class SceneVisualiser : public rclcpp::Node
{
public:
    SceneVisualiser()
        : Node("scene_visualiser"),
          tf_buffer_(this->get_clock()),
          tf_listener_(tf_buffer_)
    {
        // Defines publisher for RViz markers
        marker_publisher_ =
            this->create_publisher<visualization_msgs::msg::MarkerArray>(
                "/scene_visualiser/markers", 10);

        // Publishes markers at 50 Hz
        timer_ = this->create_wall_timer(
            20ms,
            std::bind(&SceneVisualiser::publish_markers, this));

        RCLCPP_INFO(
            this->get_logger(),
            "Scene visualiser started");
    }

private:

    void publish_markers()
    {
        visualization_msgs::msg::MarkerArray marker_array;

        visualization_msgs::msg::Marker tool_marker;

        // Attaches mesh to the UR5e end-effector frame
        tool_marker.header.frame_id = "tool0";
        tool_marker.header.stamp.sec = 0;
        tool_marker.header.stamp.nanosec = 0;
        tool_marker.frame_locked = true;

        tool_marker.ns = "tool_attachment";
        tool_marker.id = 0;

        // Defines mesh marker
        tool_marker.type =
            visualization_msgs::msg::Marker::MESH_RESOURCE;

        tool_marker.action =
            visualization_msgs::msg::Marker::ADD;

        // Assigns STL mesh
        tool_marker.mesh_resource =
            "package://visualisation/meshes/tool_attachment.stl";

        // Defines pose relative to tool0
        tool_marker.pose.position.x = 0.0;
        tool_marker.pose.position.y = 0.0;
        tool_marker.pose.position.z = 0.0;
        tool_marker.pose.orientation.x = 1.0;
        tool_marker.pose.orientation.y = 0.0;
        tool_marker.pose.orientation.z = 0.0;
        tool_marker.pose.orientation.w = 0.0;

        // Converts STL from mm to m
        tool_marker.scale.x = 0.001;
        tool_marker.scale.y = 0.001;
        tool_marker.scale.z = 0.001;

        // Sets colour to grey
        tool_marker.mesh_use_embedded_materials = false;
        tool_marker.color.r = 0.7;
        tool_marker.color.g = 0.7;
        tool_marker.color.b = 0.7;
        tool_marker.color.a = 1.0;

        // Keeps marker visible while the node continues publishing
        tool_marker.lifetime =
            rclcpp::Duration::from_seconds(0.0);

        marker_array.markers.push_back(tool_marker);

        marker_publisher_->publish(marker_array);
    }

    // Defines TF buffer and listener
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    // Defines marker publisher
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        marker_publisher_;

    // Defines timer
    rclcpp::TimerBase::SharedPtr timer_;
};


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SceneVisualiser>());
    rclcpp::shutdown();
    return 0;
}