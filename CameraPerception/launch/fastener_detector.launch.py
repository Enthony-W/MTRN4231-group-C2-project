"""Launch the fastener detector.

Default: Tony's detector headless - the same all-in-one process as the GUI
(reads the camera itself, fastest), no window; it starts on 'source' and the
C2 control panel's Detector tab runs it (start/stop, source, settings, status).
  ros2 launch fastener_detector fastener_detector.launch.py
  ros2 launch fastener_detector fastener_detector.launch.py source:=camera:0
  ros2 launch fastener_detector fastener_detector.launch.py \
      source2:=camera:http://localhost:8081/video     # camera 2 at the same time

With its window instead (tuning; pick the camera in the window):
  ros2 launch fastener_detector fastener_detector.launch.py mode:=gui

Headless, as separate ROS nodes (no GUI):
  ros2 launch fastener_detector fastener_detector.launch.py mode:=nodes source:=camera:0
  ros2 launch fastener_detector fastener_detector.launch.py mode:=nodes source:=/home/me/parts.mp4

nodes mode also starts fastener_localiser, which turns detections into
poses in metres on the tray (from tray markers 0-3) on
/fastener_detector/pieces - what task_manager picks from. The GUI publishes
that topic itself.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('fastener_detector')
    default_params = os.path.join(share, 'config', 'detector_params.yaml')
    params = LaunchConfiguration('params_file')
    gui_mode = LaunchConfigurationEquals('mode', 'gui')
    headless_mode = LaunchConfigurationEquals('mode', 'headless')
    nodes_mode = LaunchConfigurationEquals('mode', 'nodes')

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='headless',
                              choices=['headless', 'gui', 'nodes'],
                              description='headless (no window, run from the control '
                                          'panel) | gui (all-in-one window) | nodes '
                                          '(separate video_source + detector nodes)'),
        # Default: the wrist RealSense streamed from Windows (alias fastenercam)
        DeclareLaunchArgument('source', default_value='camera:http://localhost:8082/video',
                              description='headless/nodes: camera:http://localhost:8082/video '
                                          '(fastenercam), camera:0, camera:/dev/video2 '
                                          'or a file path'),
        DeclareLaunchArgument('backend', default_value='classical',
                              description='classical | yolo'),
        DeclareLaunchArgument('yolo_model', default_value=''),
        DeclareLaunchArgument('params_file', default_value=default_params),

        # ---- all-in-one GUI (node name fastener_detector) ----
        Node(package='fastener_detector', executable='gui',
             name='fastener_detector', output='screen', condition=gui_mode,
             parameters=[params,
                         {'backend': LaunchConfiguration('backend'),
                          'yolo_model': LaunchConfiguration('yolo_model')}]),

        DeclareLaunchArgument('source2', default_value='',
                              description='headless: camera 2 at the same time (as Tony\'s '
                                          '"2nd webcam"), e.g. camera:http://localhost:8081/video; '
                                          '"" = off (start it from the panel\'s Detector tab)'),
        DeclareLaunchArgument('autostart', default_value='true',
                              choices=['true', 'false'],
                              description='headless: start detecting on source at launch'),

        # ---- the same process, no window (control panel Detector tab) ----
        Node(package='fastener_detector', executable='gui',
             name='fastener_detector', output='screen', condition=headless_mode,
             parameters=[params,
                         {'backend': LaunchConfiguration('backend'),
                          'yolo_model': LaunchConfiguration('yolo_model'),
                          'headless': True,
                          'source': LaunchConfiguration('source'),
                          'source2': LaunchConfiguration('source2'),
                          # camera 2 must not publish TF base -> tray_markers:
                          # the overhead tray localiser does (task manager)
                          'cam2_find_tray': False,
                          # Tony's arm guard preview: the workspace_guard
                          # node does the real thing, no window to show it
                          'cam2_guard_overlay': False,
                          'autostart': ParameterValue(LaunchConfiguration('autostart'),
                                                      value_type=bool)}]),

        # ---- headless pipeline ----
        Node(package='fastener_detector', executable='video_source',
             name='video_source', output='screen', condition=nodes_mode,
             parameters=[params,
                         {'source': LaunchConfiguration('source')}],
             remappings=[('~/image_raw', '/camera/image_raw')]),
        Node(package='fastener_detector', executable='detector',
             name='fastener_detector', output='screen', condition=nodes_mode,
             parameters=[params,
                         {'backend': LaunchConfiguration('backend'),
                          'yolo_model': LaunchConfiguration('yolo_model'),
                          # the tray markers 0-3; 'auto' could lock onto the
                          # 4x4 reference markers instead
                          'aruco_dictionary': 'DICT_ARUCO_ORIGINAL'}],
             remappings=[('image', '/camera/image_raw')]),

        # ---- pixel detections -> poses on the tray (nodes mode) ----
        Node(package='fastener_detector', executable='localiser',
             name='fastener_localiser', output='screen', condition=nodes_mode,
             parameters=[params],
             remappings=[('~/detections', '/fastener_detector/pieces')]),
    ])
