import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# Settings saved from the control panel's Tuning tab (pick heights, magnet
# strengths, retract distances). Loaded after the values below, so a saved
# value wins, also over the pick_z_<type> launch arguments. Delete the file
# (or "Forget saved" in the Tuning tab) to go back to the values here.
TUNING_FILE = os.path.expanduser('~/.ros/c2_tuning.yaml')


def generate_launch_description():

    # Common frame: 'base', the UR robot's own base frame (the one the teach
    # pendant shows). It is base_link turned 180 deg about z, so x and y have
    # the opposite sign to base_link. The safety planes block x > 0.29 and
    # y > 0.29 in base, so the work area is negative x and y.
    base_frame = 'base'

    # Poses are [x, y, z, qx, qy, qz, qw] in base. The quaternion [1, 0, 0, 0]
    # points the tool straight down. Keep every value a float (1.0, not 1) or
    # ROS reads the list as integers.

    # Start pose, clear of the overhead camera's view of the tray
    home_pose = [-0.3, -0.2, 0.55, 1.0, 0.0, 0.0, 0.0]

    # One bin per fastener type, where MOVE_PLACE drops it. A row beside the
    # tray (which covers about x, y = -0.38 to -0.58 in sim), not on top of it
    place_hex_screw_pose = [-0.40, -0.15, 0.20, 1.0, 0.0, 0.0, 0.0]
    place_hex_bolt_pose = [-0.50, -0.15, 0.20, 1.0, 0.0, 0.0, 0.0]
    place_washer_pose = [-0.60, -0.15, 0.20, 1.0, 0.0, 0.0, 0.0]

    # Storage bin rack: the bin_<n>_place TF frames from scene_visualiser
    # (visualisation/config/cell_layout.yaml). Each frame is the magnet-face
    # target inside that bin's front slot, z along the angled approach (the
    # same for every bin and row), so the pose in it is identity. Which bin
    # each type goes to: the bin carrying the type's ArUco marker (read at
    # every Start, markers chosen in the control panel's Bins tab); before the
    # first scan, cell_layout.yaml bin_labels.
    in_bin = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    place_hex_screw_frame, place_hex_screw_pose = 'bin_0_place', in_bin
    place_hex_bolt_frame, place_hex_bolt_pose = 'bin_1_place', in_bin
    place_washer_frame, place_washer_pose = 'bin_2_place', in_bin

    # Bin scan (every Start, after the tray and rack are located): the wrist
    # camera reads all 9 bins' ArUco markers at once (bin_tags.launch.py).
    # It looks at bin_scan_target - the middle bin's marker, 34.2 mm below
    # its slot centre (card hung from the slot's bottom lip), in the bin_rack frame - from in front
    # of the rack, bin_scan_tilt_deg down from horizontal (straight on would
    # put the wrist over the robot base). bin_scan_distance = camera to that
    # marker in m; -1 = the same as above the tray (observe_height + the
    # camera's 70 mm above the magnet face = 0.37 m)
    bin_scan_frame = 'bin_rack'
    bin_scan_target = [0.0, 0.0965, 0.2631]
    bin_scan_tilt_deg = 45.0
    bin_scan_distance = 0.30

    # Tray frame: the tray pose returned by the /locate_tray service (overhead
    # camera), with its origin at the tray centre, so the centre is [0, 0].
    # observe_height: how high above it the TCP goes so the wrist camera sees
    # all 4 markers
    tray_centre = [0.0, 0.0]
    observe_height = 0.30

    # RViz only: where the simulated overhead camera says the tray centre is,
    # [x, y, z, qx, qy, qz, qw] of the tray frame in base: (-0.48, -0.48),
    # 0.68 m from the base. MoveIt IK reaches the observation pose out to about
    # 0.78 m, so this leaves ~10 cm of margin for fasteners near the far corners
    sim_tray_pose = [-0.48, -0.48, 0.15, 0.0, 0.0, 0.0, 1.0]

    saved_tuning = [TUNING_FILE] if os.path.isfile(TUNING_FILE) else []

    task_manager_node = Node(
        package='task_manager',
        executable='task_manager',
        name='task_manager',
        output='screen',
        parameters=[{
            'base_frame': base_frame,
            'tray_frame': 'tray',
            'home_frame': base_frame,
            'home_pose': home_pose,
            'place_hex_screw_frame': place_hex_screw_frame,
            'place_hex_screw_pose': place_hex_screw_pose,
            'place_hex_bolt_frame': place_hex_bolt_frame,
            'place_hex_bolt_pose': place_hex_bolt_pose,
            'place_washer_frame': place_washer_frame,
            'place_washer_pose': place_washer_pose,
            'tray_centre': tray_centre,
            'observe_height': observe_height,
            # magnet face height above the tray frame (table surface) when
            # picking = tray floor + part height. MEASURE in the lab
            'pick_z_offset': ParameterValue(LaunchConfiguration('pick_z'), value_type=float),
            # per type: washers are thinner than hex bolts / nuts, so the
            # magnet goes 8 mm lower for them (pick_z - 0.008)
            'pick_z_change_washer': -0.008,
            'pick_z_change_hex_bolt': 0.0,
            'pick_z_change_hex_screw': 0.0,
            # ...or a type's height outright (-1 = pick_z + its change above)
            'pick_z_washer': ParameterValue(LaunchConfiguration('pick_z_washer'),
                                            value_type=float),
            'pick_z_hex_bolt': ParameterValue(LaunchConfiguration('pick_z_hex_bolt'),
                                              value_type=float),
            'pick_z_hex_screw': ParameterValue(LaunchConfiguration('pick_z_hex_screw'),
                                               value_type=float),
            'pick_retract_dist': 0.05,
            'place_retract_dist': 0.025,
            'max_pick_attempts': 3,
            'magnet_strength': 100.0,       # % while picking, holding and placing
            # per type, overrides magnet_strength (-1 = use it). Tune on the robot
            'magnet_strength_hex_screw': -1.0,
            'magnet_strength_hex_bolt': -1.0,
            'magnet_strength_washer': -1.0,
            'max_goal_retries': 2,          # re-sends of a failed goal (planning)
            'skip_radius': 0.02,            # m: a part whose pick can't be planned is skipped
            'tray_mesh_yaw': 1.5707963,     # rad: tray mesh (long side along y) -> tray frame (x)
            'tick_period': 0.1,             # s between state machine steps
            'bin_place_suffix': '_place',
            # auto = scan unless use_sim (the fake cameras have no bin markers)
            'scan_bins': ParameterValue(PythonExpression([
                "'", LaunchConfiguration('scan_bins'), "' == 'true' or ('",
                LaunchConfiguration('scan_bins'), "' == 'auto' and '",
                LaunchConfiguration('use_sim'), "' != 'true')"]), value_type=bool),
            # after the workspace guard stopped a sort (a person reached in):
            # go home, locate the tray + rack and read the bin markers again
            # before the next pick / place (a part on the magnet is held throughout)
            'rescan_after_guard': True,
            'bin_scan_frame': bin_scan_frame,
            'bin_scan_target': bin_scan_target,
            'bin_scan_tilt_deg': bin_scan_tilt_deg,
            'bin_scan_distance': bin_scan_distance,
            'bin_scan_service': '/bin_tags/scan',
            'bin_scan_timeout': 10.0,
            'locate_timeout': 10.0,
            'detect_timeout': 5.0,          # s, counted after settle_time
            # s at the observe pose before a wrist camera picture counts, so
            # the arm has stopped shaking (before DETECTING and VERIFYING)
            'settle_time': 2.0,
            # Tony's fastener detector (GUI, camera 1): every piece on the
            # tray in the tray_markers frame (base -> tray_markers comes from
            # the overhead camera's /locate_tray)
            'detections_topic': '/fastener_detector/pieces',
            'use_sim': LaunchConfiguration('use_sim'),
            # false: wait for Start (or a test) from the RViz control panel
            'auto_start': ParameterValue(LaunchConfiguration('auto_start'), value_type=bool),
            'sim_tray_pose': sim_tray_pose,
            'sim_num_fasteners': LaunchConfiguration('sim_num_fasteners'),
            'sim_drop_every_n_picks': LaunchConfiguration('sim_drop_every_n_picks'),
        }] + saved_tuning,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim',
            default_value='true',
            description='Fake the overhead and wrist cameras (for RViz without cameras)',
        ),
        DeclareLaunchArgument(
            'scan_bins',
            default_value='auto',
            choices=['auto', 'true', 'false'],
            description='Read the bins\' ArUco markers at Start (needs bin_tags.launch.py); '
                        'false = bins from cell_layout.yaml; auto = true unless use_sim',
        ),
        DeclareLaunchArgument(
            'auto_start',
            default_value='true',
            description='true: sort straight away; false: wait for Start from the control panel',
        ),
        DeclareLaunchArgument(
            'pick_z',
            default_value='0.013',   # measured on the real robot with the magnet
            description='Pick height (m) above the tray frame = table surface: tray floor + part',
        ),
        DeclareLaunchArgument(
            'pick_z_washer', default_value='-1.0',
            description='Pick height (m) for washers; -1 = pick_z - 8 mm',
        ),
        DeclareLaunchArgument(
            'pick_z_hex_bolt', default_value='-1.0',
            description='Pick height (m) for hex bolts / nuts; -1 = pick_z',
        ),
        DeclareLaunchArgument(
            'pick_z_hex_screw', default_value='-1.0',
            description='Pick height (m) for hex screws; -1 = pick_z',
        ),
        DeclareLaunchArgument(
            'sim_num_fasteners',
            default_value='3',
            description='RViz only: number of fasteners on the simulated tray',
        ),
        DeclareLaunchArgument(
            'sim_drop_every_n_picks',
            default_value='0',
            description='RViz only: simulate a dropped fastener every n-th pick (0 = never)',
        ),
        task_manager_node,
    ])
