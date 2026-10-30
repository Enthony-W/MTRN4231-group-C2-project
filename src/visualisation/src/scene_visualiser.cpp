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
        // Publisher for RViz visualisation markers
        marker_publisher_ =
            this->create_publisher<visualization_msgs::msg::MarkerArray>(
                "/scene_visualiser/markers", 10);

        // Publish visualisation markers at 10 Hz
        timer_ = this->create_wall_timer(
            100ms,
            std::bind(&SceneVisualiser::publish_markers, this));

        RCLCPP_INFO(
            this->get_logger(),
            "Scene visualiser started");
    }

private:

    void publish_markers()
    {
        visualization_msgs::msg::MarkerArray marker_array;

        visualization_msgs::msg::Marker marker;

        // Attach marker to the robot end-effector frame
        marker.header.frame_id = "tool0";
        marker.header.stamp = rclcpp::Time(0);

        marker.ns = "scene_visualiser";
        marker.id = 0;

        marker.type = visualization_msgs::msg::Marker::SPHERE;
        marker.action = visualization_msgs::msg::Marker::ADD;

        // Position relative to tool0
        marker.pose.position.x = 0.0;
        marker.pose.position.y = 0.0;
        marker.pose.position.z = 0.05;

        marker.pose.orientation.x = 0.0;
        marker.pose.orientation.y = 0.0;
        marker.pose.orientation.z = 0.0;
        marker.pose.orientation.w = 1.0;

        // Sphere dimensions
        marker.scale.x = 0.02;
        marker.scale.y = 0.02;
        marker.scale.z = 0.02;

        // Marker colour: green
        marker.color.r = 0.0;
        marker.color.g = 1.0;
        marker.color.b = 0.0;
        marker.color.a = 1.0;

        // Keep marker visible while the node continues publishing
        marker.lifetime = rclcpp::Duration::from_seconds(0.0);

        marker_array.markers.push_back(marker);

        marker_publisher_->publish(marker_array);
    }

    // TF buffer and listener
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    // Marker publisher
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        marker_publisher_;

    // Timer
    rclcpp::TimerBase::SharedPtr timer_;
};


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<SceneVisualiser>());

    rclcpp::shutdown();

    return 0;
}