cmake_minimum_required(VERSION 3.8)
project(actuation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(custom_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(shape_msgs REQUIRED)

add_executable(manipulator
  src/manipulator.cpp
)

add_executable(gripper_bridge
  src/gripper_bridge.cpp
)

ament_target_dependencies(manipulator
  rclcpp
  rclcpp_action
  std_msgs
  custom_interfaces
  moveit_ros_planning_interface
  moveit_msgs
  geometric_shapes
  shape_msgs
)

ament_target_dependencies(gripper_bridge
  rclcpp
  std_msgs
  custom_interfaces
)

install(TARGETS
  manipulator
  gripper_bridge
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()
