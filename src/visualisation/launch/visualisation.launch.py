import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


# Settings saved from the control panel's Tuning tab; the scene_visualiser
# section (place_pullback) wins over cell_layout.yaml. Delete the file (Tuning
# tab: Forget saved) to go back to cell_layout.yaml.
TUNING_FILE = os.path.expanduser('~/.ros/c2_tuning.yaml')


def generate_launch_description():

    # Rack placement + bin labels (also drives /storage_bin_rack_pose)
    cell_layout = os.path.join(
        get_package_share_directory('visualisation'), 'config', 'cell_layout.yaml')

    saved_tuning = [TUNING_FILE] if os.path.isfile(TUNING_FILE) else []

    scene_visualiser_node = Node(
        package='visualisation',
        executable='scene_visualiser',
        name='scene_visualiser',
        output='screen',
        # then the control panel's saved settings (Tuning tab, place_pullback)
        parameters=[cell_layout] + saved_tuning,
    )

    return LaunchDescription([
        scene_visualiser_node,
    ])
