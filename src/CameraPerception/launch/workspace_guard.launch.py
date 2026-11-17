"""Launch the workspace guard (stops the arm when webcam 2 sees a human arm
inside the global ArUco marker area).

  ros2 launch fastener_detector workspace_guard.launch.py
  ros2 launch fastener_detector workspace_guard.launch.py source:=camera:/dev/video2
  ros2 launch fastener_detector workspace_guard.launch.py image_topic:=/overhead_camera/image_raw
  ros2 launch fastener_detector workspace_guard.launch.py zone_marker_ids:="'0 1 2 3'" show_window:=true

Every setting comes from the workspace_guard: section of
config/camera_perception.yaml. The launch arguments are optional one-off
overrides; leave them out to use the file.

Watch it:  ros2 run rqt_image_view rqt_image_view /workspace_guard/annotated_image/compressed
           ros2 topic echo /workspace_guard/stop
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

from fastener_detector import settings

# launch argument -> ROS parameter it overrides ('' = use the settings file)
OVERRIDES = ('source', 'image_topic', 'zone_marker_ids', 'show_window')


def _nodes(context):
    def arg(name):
        return context.launch_configurations.get(name, '').strip()

    cfg = settings.node_params('workspace_guard')
    over = {k: settings.cast_like(cfg[k], arg(k)) for k in OVERRIDES
            if arg(k)}
    extra = [arg('params_file')] if arg('params_file') else []
    return [Node(package='fastener_detector', executable='workspace_guard',
                 name='workspace_guard', output='screen',
                 parameters=extra + ([over] if over else []))]


def generate_launch_description():
    cfg = settings.node_params('workspace_guard')

    def arg(name, desc):
        return DeclareLaunchArgument(
            name, default_value='',
            description=f'{desc}. Empty = settings file (now "{cfg[name]}")')

    return LaunchDescription([
        arg('source', 'webcam 2: camera:2, camera:/dev/video2 or a video '
            'file'),
        arg('image_topic', 'use this image topic instead of opening the '
            'camera'),
        arg('zone_marker_ids', 'ArUco ids that mark the zone, e.g. '
            '"0 1 2 3" ("" = all seen)'),
        arg('show_window', 'also show an OpenCV window (true/false)'),
        DeclareLaunchArgument(
            'params_file', default_value='',
            description='optional extra ROS parameter file, applied on top '
                        'of camera_perception.yaml'),
        OpaqueFunction(function=_nodes),
    ])
