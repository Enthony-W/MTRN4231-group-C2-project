"""Bin ArUco tags -> what each storage bin holds.

Real wrist camera:   ros2 launch fastener_detector bin_tags.launch.py
Simulated camera:    ros2 launch fastener_detector bin_tags.launch.py use_sim:=true
Watch it:            rqt_image_view /bin_tag_detector/annotated_image
Result:              ros2 topic echo /cell/bin_tags
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    image_topic = LaunchConfiguration('image_topic')
    info_topic = LaunchConfiguration('camera_info_topic')
    common = {
        'image_topic': image_topic,
        'camera_info_topic': info_topic,
        'camera_frame': 'wrist_camera_optical',
        'tag_size_m': 0.020,              # printed black square side - MEASURE
        'dictionary': 'DICT_4X4_50',
        # tag centre in its bin's frame (x down, z into the bin): stick each
        # tag 30 mm below its bin's slot, centred, on the front face
        'tag_offset_m': [0.030, 0.0, -0.012],
    }
    return LaunchDescription([
        DeclareLaunchArgument('use_sim', default_value='false',
                              description='Draw the tags with a simulated wrist camera'),
        DeclareLaunchArgument('image_topic', default_value='/wrist/color/image_raw'),
        DeclareLaunchArgument('camera_info_topic',
                              default_value='/wrist/color/camera_info'),
        Node(package='fastener_detector', executable='bin_tags',
             name='bin_tag_detector', output='screen',
             parameters=[common, {
                 # tag ID -> fastener type (ids 0-3 are the tray, 10+ the base markers)
                 'tag_types': '20:hex_screw, 21:hex_bolt, 22:washer',
                 'match_dist_m': 0.03,
             }]),
        Node(package='fastener_detector', executable='sim_wrist_camera',
             name='sim_wrist_camera', output='screen',
             condition=IfCondition(LaunchConfiguration('use_sim')),
             parameters=[common, {
                 # bin index : tag id. Washer and screw swapped from
                 # cell_layout.yaml on purpose, to show the tags win
                 'sim_tags': '0:22, 1:21, 2:20',
             }]),
    ])
