"""The whole cell on the REAL robot, in one command (lab PC).

    ros2 launch c2_bringup lab.launch.py
    ros2 launch c2_bringup lab.launch.py robot_ip:=192.168.0.100 gripper_port:=/dev/ttyACM0 pick_z:=0.013
    ros2 launch c2_bringup lab.launch.py workspace_guard:=false

Starts everything at once - RViz with the C2 control panel, UR driver +
MoveIt + manipulator + gripper bridge, the detector GUI (wrist camera), the
bin marker reader, the overhead camera + tray localiser, the workspace guard,
the scene visualiser and the task manager. Nothing waits for anything else:
the panel's device table (top left) turns green as each part connects.

Before: the Windows camera streams must be running (scripts/start_detector.sh,
overhead :8081, wrist :8082), and the workspace built and sourced
(colcon build && source install/setup.bash).
Then press Play on the pendant (External Control URCap program) when the
driver says it is waiting for the robot (~20 s).
Nothing moves until you press a button in the panel. Stop: Ctrl+C here
(E-stop on the pendant first if the arm is moving).
"""
import glob
import os
import subprocess

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])),
        launch_arguments=args.items())


def checks(context):
    """Warnings before anything starts (as the old run_lab.sh did)."""
    out = []
    port = LaunchConfiguration('gripper_port').perform(context)
    if not os.path.exists(port):
        out.append(LogInfo(msg=f'WARNING: {port} not found - is the Arduino plugged in? '
                               '(ls /dev/ttyACM* /dev/ttyUSB*)'))
    ip = LaunchConfiguration('robot_ip').perform(context)
    try:
        ok = subprocess.run(['ping', '-c1', '-W2', ip], stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL, timeout=5).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        ok = False
    if not ok:
        out.append(LogInfo(msg=f'WARNING: cannot ping the robot at {ip}'))
    # Stale FastDDS shared-memory files from a crashed run make nodes deaf.
    # This runs before anything else starts (ROS nodes already running outside
    # this launch lose their shared memory too: clean_shm:=false to keep them)
    if LaunchConfiguration('clean_shm').perform(context) == 'true':
        for f in glob.glob('/dev/shm/fastrtps_*') + glob.glob('/dev/shm/sem.fastrtps_*'):
            try:
                os.remove(f)
            except OSError:
                pass
    return out


def generate_launch_description():
    robot_ip = LaunchConfiguration('robot_ip')
    guard = LaunchConfiguration('workspace_guard')
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.0.100'),
        DeclareLaunchArgument('gripper_port', default_value='/dev/ttyACM0',
                              description='Arduino serial port'),
        DeclareLaunchArgument('pick_z', default_value='0.015',
                              description='magnet face height above the table when '
                                          'picking (tray floor + part), m'),
        DeclareLaunchArgument('overhead_source',
                              default_value='camera:http://localhost:8081/video',
                              description='overhead camera (Windows stream, or camera:N)'),
        DeclareLaunchArgument('wrist_source',
                              default_value='camera:http://localhost:8082/video',
                              description='wrist camera for the bin marker reader'),
        DeclareLaunchArgument('workspace_guard', default_value='true',
                              choices=['true', 'false'],
                              description='overhead camera watching for a person\'s arm; '
                                          'with it on the arm will not move until the guard '
                                          'has seen table markers 7-10 (switch in the panel)'),

        DeclareLaunchArgument('clean_shm', default_value='true', choices=['true', 'false'],
                              description='remove stale FastDDS shared memory first'),

        OpaqueFunction(function=checks),

        include('c2_control_panel', 'control_gui.launch.py'),
        include('actuation', 'actuation.launch.py',
                robot_ip=robot_ip,
                gripper_port=LaunchConfiguration('gripper_port'),
                rviz='false',
                workspace_guard=guard),
        include('fastener_detector', 'fastener_detector.launch.py'),
        include('fastener_detector', 'bin_tags.launch.py',
                source=LaunchConfiguration('wrist_source')),
        include('fastener_detector', 'overhead_camera.launch.py',
                source=LaunchConfiguration('overhead_source')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('fastener_detector'), 'launch',
                 'workspace_guard.launch.py'])),
            launch_arguments={'image_topic': '/overhead_camera/image_raw'}.items(),
            condition=IfCondition(guard)),
        include('visualisation', 'visualisation.launch.py'),
        include('task_manager', 'task_manager.launch.py',
                use_sim='false', auto_start='false',
                pick_z=LaunchConfiguration('pick_z')),

        LogInfo(msg='Started everything. RViz opens with the C2 Control panel.'),
        LogInfo(msg='>>> When the driver says it is waiting for the robot (~20 s), press '
                    'Play on the pendant (External Control URCap program) <<<'),
        LogInfo(msg='In the panel: 0. Bins tab (marker 20-28 for each type)  '
                    '1. Test parts tab  2. Start (hand on the E-stop).  '
                    'Stop everything: Ctrl+C here.'),
    ])
