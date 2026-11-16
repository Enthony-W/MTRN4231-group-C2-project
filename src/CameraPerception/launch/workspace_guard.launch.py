"""Launch the workspace guard (stops the arm when webcam 2 sees a human arm
inside the global ArUco marker area).

  ros2 launch fastener_detector workspace_guard.launch.py
  ros2 launch fastener_detector workspace_guard.launch.py source:=camera:/dev/video2
  ros2 launch fastener_detector workspace_guard.launch.py image_topic:=/overhead_camera/image_raw
  ros2 launch fastener_detector workspace_guard.launch.py zone_marker_ids:="'0 1 2 3'" show_window:=true

Watch it:  ros2 run rqt_image_view rqt_image_view /workspace_guard/annotated_image/compressed
           ros2 topic echo /workspace_guard/stop
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('fastener_detector')
    default_params = os.path.join(share, 'config', 'workspace_guard.yaml')

    def arg(name, default, desc):
        return DeclareLaunchArgument(name, default_value=default,
                                     description=desc)

    return LaunchDescription([
        arg('params_file', default_params, 'guard parameter file'),
        arg('source', 'camera:2', 'webcam 2: camera:2, camera:/dev/video2 '
            'or a video file'),
        arg('image_topic', '', 'use this image topic instead of opening '
            'the camera'),
        arg('zone_marker_ids', '', 'ArUco ids that mark the zone, e.g. '
            '"0 1 2 3" ("" = all seen)'),
        arg('show_window', 'false', 'also show an OpenCV window'),
        Node(package='fastener_detector', executable='workspace_guard',
             name='workspace_guard', output='screen',
             parameters=[
                 LaunchConfiguration('params_file'),
                 {'source': LaunchConfiguration('source'),
                  'image_topic': LaunchConfiguration('image_topic'),
                  'zone_marker_ids': ParameterValue(
                      LaunchConfiguration('zone_marker_ids'),
                      value_type=str),
                  'show_window': ParameterValue(
                      LaunchConfiguration('show_window'),
                      value_type=bool)}]),
    ])
