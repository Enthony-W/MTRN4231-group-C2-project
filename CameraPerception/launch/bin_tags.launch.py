"""Bin ArUco markers -> which marker is in which bin slot (/bin_tags/scan).

Real wrist camera:   ros2 launch fastener_detector bin_tags.launch.py
                     (reads the Windows stream fastenercam, :8082, like the GUI)
Simulated camera:    ros2 launch fastener_detector bin_tags.launch.py use_sim:=true
Scan by hand:        ros2 service call /bin_tags/scan std_srvs/srv/Trigger
Watch it:            rqt_image_view /bin_tag_detector/annotated_image
Result:              ros2 topic echo /cell/bin_markers
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    image_topic = LaunchConfiguration('image_topic')
    info_topic = LaunchConfiguration('camera_info_topic')
    common = {
        'image_topic': image_topic,
        'camera_info_topic': info_topic,
        'camera_frame': 'wrist_camera_optical',
        'tag_size_m': 0.025,              # printed black square side - MEASURE
        'dictionary': 'DICT_4X4_50',
        # marker centre in its bin's frame: 46 x 33 mm card hooked over the slot's
        # bottom lip -> 34.2 mm below the slot centre, on the front face.
        # Marker centre b metres below the slot centre instead (bin frame is
        # tilted 10 deg): x = 0.0020 + 0.985 * (b - 0.0021),
        #                 z = -0.0116 + 0.174 * (b - 0.0021)
        'tag_offset_m': [0.0337, 0.0, -0.0060],
    }
    return LaunchDescription([
        DeclareLaunchArgument('use_sim', default_value='false',
                              description='Draw the markers with a simulated wrist camera'),
        DeclareLaunchArgument('source', default_value='camera:http://localhost:8082/video',
                              description='wrist camera (real only): the fastenercam '
                                          'stream, camera:N or camera:/dev/videoN'),
        DeclareLaunchArgument('image_topic', default_value='/wrist/color/image_raw'),
        DeclareLaunchArgument('camera_info_topic',
                              default_value='/wrist/color/camera_info'),
        Node(package='fastener_detector', executable='bin_tags',
             name='bin_tag_detector', output='screen',
             parameters=[common, {
                 'marker_ids': '20-28',   # the 9 bin markers (0-15 are tray/table/rack)
                 'match_dist_m': 0.03,
                 'scan_time_s': 2.0,
             }]),
        # Real: a second reader of the wrist camera stream (the GUI has its own)
        Node(package='fastener_detector', executable='video_source',
             name='wrist_video_source', output='screen',
             condition=UnlessCondition(LaunchConfiguration('use_sim')),
             parameters=[{'source': LaunchConfiguration('source'),
                          'frame_id': 'wrist_camera_optical',
                          'fps': 5.0}],
             remappings=[('~/image_raw', image_topic)]),
        Node(package='fastener_detector', executable='sim_wrist_camera',
             name='sim_wrist_camera', output='screen',
             condition=IfCondition(LaunchConfiguration('use_sim')),
             parameters=[common, {
                 # bin index : marker id. 22 (washer) and 20 (screw) swapped
                 # from cell_layout.yaml on purpose, to show the markers win
                 'sim_tags': '0:22, 1:21, 2:20, 3:23, 4:24, 5:25, 6:26, 7:27, 8:28',
             }]),
    ])
