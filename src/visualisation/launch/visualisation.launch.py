import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    # Rack placement + bin labels (also drives /storage_bin_rack_pose)
    cell_layout = os.path.join(
        get_package_share_directory('visualisation'), 'config', 'cell_layout.yaml')

    scene_visualiser_node = Node(
        package='visualisation',
        executable='scene_visualiser',
        name='scene_visualiser',
        output='screen',
        parameters=[cell_layout],
    )

    return LaunchDescription([
        scene_visualiser_node,
    ])
