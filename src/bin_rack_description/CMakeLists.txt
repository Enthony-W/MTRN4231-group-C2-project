cmake_minimum_required(VERSION 3.8)
project(bin_rack_description)

find_package(ament_cmake REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(tf2 REQUIRED)

# Header-only helper: include/bin_rack_description/bin_rack_scene.hpp
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY meshes urdf launch config DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_dependencies(geometric_shapes geometry_msgs moveit_msgs shape_msgs tf2)
ament_package()
