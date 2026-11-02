"""Overhead camera: video source + tray localiser (/locate_tray service).

  ros2 launch fastener_detector overhead_camera.launch.py source:=camera:0
  ros2 launch fastener_detector overhead_camera.launch.py \
      source:=camera:http://172.20.10.1:4747/video        (iPhone, DroidCam)

The task manager calls /locate_tray in LOCATING_TRAY (with use_sim:=false).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('fastener_detector')
    params = os.path.join(share, 'config', 'detector_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('source', default_value='camera:0',
                              description='camera:0, camera:/dev/video2, '
                                          'camera:http://... or a video/image file'),

        # max_width 960: full-size phone frames (~6 MB raw) are dropped between
        # nodes with best-effort camera QoS, so the localiser never gets one
        Node(package='fastener_detector', executable='video_source',
             name='overhead_video_source', output='screen',
             parameters=[{'source': LaunchConfiguration('source'),
                          'frame_id': 'overhead_camera',
                          'max_width': 960}],
             remappings=[('~/image_raw', '/overhead_camera/image_raw')]),

        Node(package='fastener_detector', executable='tray_localiser',
             name='tray_localiser', output='screen', parameters=[params]),
    ])
