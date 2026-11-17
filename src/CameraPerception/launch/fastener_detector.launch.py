"""Launch the fastener detector.

Default: the all-in-one GUI (reads the camera / video itself - fastest).
  ros2 launch fastener_detector fastener_detector.launch.py

Headless, as separate ROS nodes (no GUI):
  ros2 launch fastener_detector fastener_detector.launch.py mode:=nodes source:=camera:0
  ros2 launch fastener_detector fastener_detector.launch.py mode:=nodes source:=/home/me/parts.mp4

Every setting comes from config/camera_perception.yaml. The launch
arguments below are optional one-off overrides; leave them out to use the
file. params_file:=... adds an extra ROS-style parameter file on top.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

from fastener_detector import settings

# launch argument -> ROS parameter it overrides ('' = use the settings file)
OVERRIDES = ('source', 'backend', 'yolo_model')


def _nodes(context):
    def arg(name):
        return context.launch_configurations.get(name, '').strip()

    det_cfg = settings.node_params('fastener_detector')
    vs_cfg = settings.node_params('video_source')
    over = {k: settings.cast_like(det_cfg[k], arg(k))
            for k in OVERRIDES if arg(k)}
    extra = [arg('params_file')] if arg('params_file') else []
    mode = arg('mode') or 'gui'
    topic = vs_cfg['image_topic']

    if mode == 'gui':
        return [Node(package='fastener_detector', executable='gui',
                     name='fastener_detector', output='screen',
                     parameters=extra + ([over] if over else []))]
    if mode != 'nodes':
        raise RuntimeError(f'mode:={mode}: use gui or nodes')
    vs_over = {'source': over['source']} if 'source' in over else {}
    det_over = {k: v for k, v in over.items() if k != 'source'}
    return [
        Node(package='fastener_detector', executable='video_source',
             name='video_source', output='screen',
             parameters=extra + ([vs_over] if vs_over else []),
             remappings=[('~/image_raw', topic)]),
        Node(package='fastener_detector', executable='detector',
             name='fastener_detector', output='screen',
             parameters=extra + ([det_over] if det_over else []),
             remappings=[('image', topic)]),
    ]


def generate_launch_description():
    cfg = settings.node_params('fastener_detector')
    where = str(settings.config_path())
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='gui',
                              description='gui (all-in-one window) | nodes '
                                          '(headless video_source + detector)'),
        DeclareLaunchArgument(
            'source', default_value='',
            description='camera:0, camera:/dev/video2 or a file path. '
                        f'Empty = fastener_detector.source in {where} '
                        f'(now "{cfg["source"]}")'),
        DeclareLaunchArgument(
            'backend', default_value='',
            description=f'classical | yolo. Empty = settings file '
                        f'(now "{cfg["backend"]}")'),
        DeclareLaunchArgument(
            'yolo_model', default_value='',
            description=f'Empty = settings file (now "{cfg["yolo_model"]}")'),
        DeclareLaunchArgument(
            'params_file', default_value='',
            description='optional extra ROS parameter file, applied on top '
                        'of camera_perception.yaml'),
        OpaqueFunction(function=_nodes),
    ])
