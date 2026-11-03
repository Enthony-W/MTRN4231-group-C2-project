from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    port = LaunchConfiguration("port")
    simulate = LaunchConfiguration("simulate")
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/ttyACM0",
                              description="Arduino serial port"),
        DeclareLaunchArgument("simulate", default_value="false",
                              description="true = no Arduino, acknowledge all requests"),
        Node(
            package="actuation",
            executable="gripper_bridge",
            name="gripper_bridge",
            output="screen",
            parameters=[{
                "port": port,
                "simulate": ParameterValue(simulate, value_type=bool),
                "baud": 115200,
                "service_name": "/set_magnet",
                "state_topic": "/gripper/state",
                "heartbeat_period_ms": 1000,
                "reply_timeout_ms": 500,
            }],
        ),
    ])
