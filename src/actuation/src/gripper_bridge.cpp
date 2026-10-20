#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "custom_interfaces/srv/set_magnet.hpp"

class GripperBridge : public rclcpp::Node
{
public:
  GripperBridge() : Node("gripper_bridge")
  {
    service_ = create_service<custom_interfaces::srv::SetMagnet>(
      "/set_magnet",
      [this](
        const std::shared_ptr<custom_interfaces::srv::SetMagnet::Request> request,
        std::shared_ptr<custom_interfaces::srv::SetMagnet::Response> response)
      {
        RCLCPP_INFO(
          get_logger(),
          "Received magnet strength request: %.1f%%",
          static_cast<double>(request->strength_percent));

        response->success = true;

        RCLCPP_INFO(get_logger(), "Gripper service returning success=true");
      });

    RCLCPP_INFO(get_logger(), "Gripper service ready at /set_magnet");
  }

private:
  rclcpp::Service<custom_interfaces::srv::SetMagnet>::SharedPtr service_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GripperBridge>());
  rclcpp::shutdown();
  return 0;
}