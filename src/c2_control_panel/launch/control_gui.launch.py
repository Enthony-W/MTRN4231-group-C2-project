"""RViz with the C2 control panel (start/stop, counts, both cameras, part tests).

    ros2 launch c2_control_panel control_gui.launch.py

Start the robot without its own RViz (actuation.launch.py rviz:=false) and the
task manager waiting for Start (task_manager.launch.py auto_start:=false).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('c2_control_panel'),
                          'rviz', 'c2_control.rviz')
    return LaunchDescription([
        Node(package='rviz2', executable='rviz2', name='c2_rviz', output='screen',
             arguments=['-d', config]),
    ])
