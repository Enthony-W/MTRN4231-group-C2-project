"""The whole cell SIMULATED, in one command (no robot, cameras or Arduino).

    ros2 launch c2_bringup sim.launch.py

Fake UR5e (MoveIt with mock hardware), simulated magnet, simulated cameras
(tests/fake_cams.py: overhead photo with tray + rack markers, camera 1's
pieces and picture), simulated wrist camera for the bin markers, the tray
localiser, the scene visualiser and the task manager, with RViz and the C2
control panel. The same topics as in the lab, so the panel works the same.
The robot takes ~30 s (MoveIt) to turn green in the device table.

Build and source first: colcon build && source install/setup.bash
Stop: Ctrl+C here.
"""
import glob
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])),
        launch_arguments=args.items())


def default_workspace():
    """The repo = colcon workspace: <ws>/install/c2_bringup/share/c2_bringup."""
    return str(Path(get_package_share_directory('c2_bringup')).parents[3])


def clean_shm(context):
    """Stale FastDDS shared-memory files from a crashed run make nodes deaf.
    Runs before anything else starts (ROS nodes already running outside this
    launch lose their shared memory too: clean_shm:=false to keep them)."""
    if LaunchConfiguration('clean_shm').perform(context) == 'true':
        for f in glob.glob('/dev/shm/fastrtps_*') + glob.glob('/dev/shm/sem.fastrtps_*'):
            try:
                os.remove(f)
            except OSError:
                pass
    return []


def sim_cameras(context):
    ws = LaunchConfiguration('workspace').perform(context)
    script = os.path.join(ws, 'tests', 'fake_cams.py')
    if not os.path.isfile(script):
        return [LogInfo(msg=f'ERROR: {script} not found - set workspace:=<repo folder>')]
    return [ExecuteProcess(
        cmd=['python3', script, os.path.join(ws, 'src', 'CameraPerception', 'test')],
        name='fake_cams', output='screen')]


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('fastener_detector'), 'config',
                                   'detector_params.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('workspace', default_value=default_workspace(),
                              description='repo folder (for tests/fake_cams.py)'),
        DeclareLaunchArgument('clean_shm', default_value='true', choices=['true', 'false'],
                              description='remove stale FastDDS shared memory first'),
        OpaqueFunction(function=clean_shm),

        include('c2_control_panel', 'control_gui.launch.py'),
        include('actuation', 'actuation.launch.py', rviz='false'),
        include('visualisation', 'visualisation.launch.py'),
        OpaqueFunction(function=sim_cameras),
        include('fastener_detector', 'bin_tags.launch.py', use_sim='true'),
        Node(package='fastener_detector', executable='tray_localiser',
             name='tray_localiser', output='screen', parameters=[params]),
        include('task_manager', 'task_manager.launch.py',
                use_sim='false', auto_start='false'),

        LogInfo(msg='RViz opens with the C2 Control panel. The device table turns green '
                    'as the robot (~30 s), cameras and magnet come up.'),
        LogInfo(msg='Start = sort the tray, Stop = after this fastener, ABORT = cancel the '
                    'move now, magnet off. Test parts tab = each part on its own. Stop: Ctrl+C here.'),
    ])
