from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    visualisation_dir = get_package_share_directory('visualisation')

    rviz_config = os.path.join(
        visualisation_dir,
        'config',
        'scene_visualiser.rviz'
    )

    scene_visualiser_node = Node(
        package='visualisation',
        executable='scene_visualiser',
        name='scene_visualiser',
        output='screen'
    )

    return LaunchDescription([
        scene_visualiser_node,
    ])