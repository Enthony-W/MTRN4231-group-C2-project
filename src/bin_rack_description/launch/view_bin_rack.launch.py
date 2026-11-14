"""ros2 launch bin_rack_description view_bin_rack.launch.py"""
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("bin_rack_description"), "urdf", "bin_rack_view.urdf.xacro"])
    description = ParameterValue(
        Command([PathJoinSubstitution([FindExecutable(name="xacro")]), " ", xacro_file]),
        value_type=str)
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}]),
        Node(package="rviz2", executable="rviz2", arguments=["-f", "world"]),
    ])
