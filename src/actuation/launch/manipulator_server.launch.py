import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ur_type = LaunchConfiguration("ur_type")
    prefix = LaunchConfiguration("prefix")
    safety_limits = LaunchConfiguration("safety_limits")
    safety_pos_margin = LaunchConfiguration("safety_pos_margin")
    safety_k_position = LaunchConfiguration("safety_k_position")

    description_package = "ur_description"
    moveit_config_package = "ur_moveit_config"

    joint_limit_params = PathJoinSubstitution([
        FindPackageShare(description_package),
        "config", ur_type, "joint_limits.yaml"
    ])
    kinematics_params = PathJoinSubstitution([
        FindPackageShare(description_package),
        "config", ur_type, "default_kinematics.yaml"
    ])
    physical_params = PathJoinSubstitution([
        FindPackageShare(description_package),
        "config", ur_type, "physical_parameters.yaml"
    ])
    visual_params = PathJoinSubstitution([
        FindPackageShare(description_package),
        "config", ur_type, "visual_parameters.yaml"
    ])

    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        " ",
        PathJoinSubstitution([
            FindPackageShare(description_package),
            "urdf", "ur.urdf.xacro"
        ]),
        " ",
        "robot_ip:=xxx.yyy.zzz.www",
        " ",
        "joint_limit_params:=", joint_limit_params,
        " ",
        "kinematics_params:=", kinematics_params,
        " ",
        "physical_params:=", physical_params,
        " ",
        "visual_params:=", visual_params,
        " ",
        "safety_limits:=", safety_limits,
        " ",
        "safety_pos_margin:=", safety_pos_margin,
        " ",
        "safety_k_position:=", safety_k_position,
        " ",
        "name:=ur",
        " ",
        "ur_type:=", ur_type,
        " ",
        "script_filename:=ros_control.urscript",
        " ",
        "input_recipe_filename:=rtde_input_recipe.txt",
        " ",
        "output_recipe_filename:=rtde_output_recipe.txt",
        " ",
        "prefix:=", prefix,
    ])

    robot_description = {
        "robot_description": robot_description_content
    }

    robot_description_semantic_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        " ",
        PathJoinSubstitution([
            FindPackageShare(moveit_config_package),
            "srdf", "ur.srdf.xacro"
        ]),
        " ",
        "name:=ur",
        " ",
        "prefix:=", prefix,
    ])

    robot_description_semantic = {
        "robot_description_semantic": robot_description_semantic_content
    }

    robot_description_kinematics = PathJoinSubstitution([
        FindPackageShare(moveit_config_package),
        "config", "kinematics.yaml"
    ])

    manipulator_server = Node(
        package="actuation",
        executable="manipulator_server",
        name="manipulator_server",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5e",
            choices=["ur3", "ur3e", "ur5", "ur5e", "ur10", "ur10e", "ur16e"],
        ),
        DeclareLaunchArgument("prefix", default_value='""'),
        DeclareLaunchArgument("safety_limits", default_value="true"),
        DeclareLaunchArgument("safety_pos_margin", default_value="0.15"),
        DeclareLaunchArgument("safety_k_position", default_value="20"),
        manipulator_server,
    ])
