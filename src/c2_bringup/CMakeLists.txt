cmake_minimum_required(VERSION 3.8)
project(c2_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# controller_watch.py: logs what switches the UR trajectory controller
install(PROGRAMS scripts/controller_watch.py DESTINATION lib/${PROJECT_NAME})

ament_package()
