#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "task_manager/task_manager.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TaskManager>());
  rclcpp::shutdown();
  return 0;
}
