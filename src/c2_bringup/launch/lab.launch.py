"""The whole cell on the REAL robot, in one command (lab PC).

    ros2 launch c2_bringup lab.launch.py
    ros2 launch c2_bringup lab.launch.py robot_ip:=192.168.0.100 gripper_port:=/dev/ttyACM0 pick_z:=0.013
    ros2 launch c2_bringup lab.launch.py workspace_guard:=false
    ros2 launch c2_bringup lab.launch.py detector_gui:=true

Starts everything at once - RViz with the C2 control panel, UR driver +
MoveIt + manipulator + gripper bridge, the fastener detector (wrist camera,
no window: run from the panel's Detector tab; detector_gui:=true for Tony's
window), the bin marker reader, the overhead camera + tray localiser, the
workspace guard, the scene visualiser and the task manager. Nothing waits for anything else:
the panel's device table (top left) turns green as each part connects.

It also starts the Windows camera streams (overhead :8081, wrist :8082) that
are not running yet (scripts/start_detector.sh; camera_streams:=false to
skip) and stops them at the end. The camera nodes keep retrying until the
streams are up. Before: the workspace built and sourced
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
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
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


def camera_streams(context):
    """The Windows camera streams (overhead :8081, wrist :8082) via
    scripts/start_detector.sh: starts the ones not already running, stops
    them again when this launch stops. The camera nodes retry until they
    are up."""
    if LaunchConfiguration('camera_streams').perform(context) != 'true':
        return []
    ws = LaunchConfiguration('workspace').perform(context)
    script = os.path.join(ws, 'scripts', 'start_detector.sh')
    if not os.path.isfile(script):
        return [LogInfo(msg=f'WARNING: {script} not found - start the camera streams '
                            'yourself, or set workspace:=<repo folder>')]
    return [ExecuteProcess(cmd=['bash', script], name='camera_streams', output='screen',
                           additional_env={'C2_FROM_LAUNCH': '1'})]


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
        DeclareLaunchArgument('pick_z_washer', default_value='-1.0',
                              description='pick height for washers, m; -1 = pick_z - 8 mm '
                                          '(pick_z_change_washer in task_manager.launch.py)'),
        DeclareLaunchArgument('pick_z_hex_bolt', default_value='-1.0',
                              description='pick height for hex bolts / nuts, m; -1 = pick_z'),
        DeclareLaunchArgument('pick_z_hex_screw', default_value='-1.0',
                              description='pick height for hex screws, m; -1 = pick_z'),
        DeclareLaunchArgument('overhead_source',
                              default_value='camera:http://localhost:8081/video',
                              description='overhead camera (Windows stream, or camera:N)'),
        DeclareLaunchArgument('wrist_source',
                              default_value='camera:http://localhost:8082/video',
                              description='wrist camera: bin marker reader and the '
                                          'fastener detector'),
        DeclareLaunchArgument('camera_streams', default_value='true',
                              choices=['true', 'false'],
                              description='start the Windows camera streams (overhead :8081, '
                                          'wrist :8082) not already running, and stop them '
                                          'at the end (scripts/start_detector.sh)'),
        DeclareLaunchArgument('workspace', default_value=default_workspace(),
                              description='repo folder (for scripts/start_detector.sh)'),
        DeclareLaunchArgument('detector_source2', default_value='',
                              description='part detector camera 2 at the same time, e.g. '
                                          'camera:http://localhost:8081/video ("" = off; '
                                          'it can also be started in the Detector tab)'),
        DeclareLaunchArgument('detector_gui', default_value='false',
                              choices=['true', 'false'],
                              description='true = Tony\'s detector window (tuning); '
                                          'false = headless, run from the panel\'s '
                                          'Detector tab'),
        DeclareLaunchArgument('workspace_guard', default_value='true',
                              choices=['true', 'false'],
                              description='overhead camera watching for a person\'s arm; '
                                          'with it on the arm will not move until the guard '
                                          'has seen table markers 7-10 (switch in the panel)'),

        DeclareLaunchArgument('clean_shm', default_value='true', choices=['true', 'false'],
                              description='remove stale FastDDS shared memory first'),

        OpaqueFunction(function=checks),
        OpaqueFunction(function=camera_streams),

        include('c2_control_panel', 'control_gui.launch.py'),
        include('actuation', 'actuation.launch.py',
                robot_ip=robot_ip,
                gripper_port=LaunchConfiguration('gripper_port'),
                rviz='false',
                workspace_guard=guard),
        include('fastener_detector', 'fastener_detector.launch.py',
                mode=PythonExpression(["'gui' if '", LaunchConfiguration('detector_gui'),
                                       "' == 'true' else 'headless'"]),
                source=LaunchConfiguration('wrist_source'),
                source2=LaunchConfiguration('detector_source2')),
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
        # writes every controller change (scaled_joint_trajectory_controller
        # -> joint_trajectory_controller ...) with what could have caused it
        # to <workspace>/logs/controllers.txt; Health tab shows the active one
        Node(package='c2_bringup', executable='controller_watch.py',
             name='controller_watch', output='screen'),
        include('task_manager', 'task_manager.launch.py',
                use_sim='false', auto_start='false',
                pick_z=LaunchConfiguration('pick_z'),
                pick_z_washer=LaunchConfiguration('pick_z_washer'),
                pick_z_hex_bolt=LaunchConfiguration('pick_z_hex_bolt'),
                pick_z_hex_screw=LaunchConfiguration('pick_z_hex_screw')),

        LogInfo(msg='Started everything. RViz opens with the C2 Control panel.'),
        LogInfo(msg='>>> When the driver says it is waiting for the robot (~20 s), press '
                    'Play on the pendant (External Control URCap program) <<<'),
        LogInfo(msg='In the panel: 0. Bins tab (marker 20-28 for each type)  '
                    '1. Test parts tab  2. Start (hand on the E-stop).  '
                    'Stop everything: Ctrl+C here.'),
    ])
