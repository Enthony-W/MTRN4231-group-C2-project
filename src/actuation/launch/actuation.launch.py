import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):

    # Reads launch arguments
    robot_ip = LaunchConfiguration("robot_ip").perform(context)
    ur_type = LaunchConfiguration("ur_type").perform(context)
    prefix = LaunchConfiguration("prefix")
    safety_limits = LaunchConfiguration("safety_limits")
    safety_pos_margin = LaunchConfiguration("safety_pos_margin")
    safety_k_position = LaunchConfiguration("safety_k_position")

    # Selects fake or real hardware
    if robot_ip == "":
        use_fake_hardware = "true"

        # Inputs a fake IP for fake hardware
        robot_ip = "192.0.2.1"

        initial_joint_controller = "joint_trajectory_controller"
        launch_dashboard_client = "false"

        print("\nStarting UR5e with FAKE hardware\n")

    else:
        use_fake_hardware = "false"

        # MoveIt sends trajectories to joint_trajectory_controller (the default
        # in ur_moveit_config's controllers.yaml), so start that one here too.
        # With scaled_joint_trajectory_controller the controllers had to be
        # switched by hand after every launch.
        initial_joint_controller = "joint_trajectory_controller"
        launch_dashboard_client = "true"

        print("\nStarting UR5e with REAL hardware at " + robot_ip + "\n")

    # Defines package locations
    description_package = "visualisation"
    description_file = "ur_with_attachment.urdf.xacro"
    moveit_config_package = "ur_moveit_config"

    description_share = get_package_share_directory(
        description_package
    )

    moveit_config_share = get_package_share_directory(
        moveit_config_package
    )

    # ---------------------------------------------------------
    # 1. UR ROBOT DRIVER
    # ---------------------------------------------------------

    ur_driver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("actuation"),
                "launch",
                "ur_driver",
                "ur_control.launch.py",
            )
        ),
        launch_arguments={
            "ur_type": ur_type,
            "robot_ip": robot_ip,
            "use_fake_hardware": use_fake_hardware,
            "initial_joint_controller": initial_joint_controller,
            "description_package": description_package,
            "description_file": description_file,
            "safety_limits": LaunchConfiguration("safety_limits"),
            "safety_pos_margin": LaunchConfiguration("safety_pos_margin"),
            "safety_k_position": LaunchConfiguration("safety_k_position"),
            "launch_rviz": "false",
            "launch_dashboard_client": launch_dashboard_client,
        }.items(),
    )

    # ---------------------------------------------------------
    # 2. MOVEIT
    # ---------------------------------------------------------

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("actuation"),
                "launch",
                "ur_moveit",
                "ur_moveit.launch.py",
            )
        ),
        launch_arguments={
            "ur_type": ur_type,
            "use_fake_hardware": use_fake_hardware,
            "use_sim_time": use_fake_hardware,
            "description_package": description_package,
            "description_file": description_file,
            "moveit_config_package": "ur_moveit_config",
            "moveit_config_file": "ur.srdf.xacro",
            "safety_limits": LaunchConfiguration("safety_limits"),
            "safety_pos_margin": LaunchConfiguration("safety_pos_margin"),
            "safety_k_position": LaunchConfiguration("safety_k_position"),
            "prefix": prefix,
            "launch_servo": "false",
            "launch_rviz": LaunchConfiguration("rviz"),
        }.items(),
    )

    # ---------------------------------------------------------
    # 3. ROBOT DESCRIPTION FOR THE CUSTOM MANIPULATOR NODE
    # ---------------------------------------------------------

    joint_limit_params = PathJoinSubstitution([
        FindPackageShare(description_package),
        "config",
        ur_type,
        "joint_limits.yaml",
    ])

    kinematics_params = PathJoinSubstitution([
        FindPackageShare(description_package),
        "config",
        ur_type,
        "default_kinematics.yaml",
    ])

    physical_params = PathJoinSubstitution([
        FindPackageShare(description_package),
        "config",
        ur_type,
        "physical_parameters.yaml",
    ])

    visual_params = PathJoinSubstitution([
        FindPackageShare(description_package),
        "config",
        ur_type,
        "visual_parameters.yaml",
    ])

    robot_description_content = Command([
        PathJoinSubstitution([
            FindExecutable(name="xacro")
        ]),
        " ",
        os.path.join(
            description_share,
            "urdf",
            description_file,
        ),
        " ",
        "robot_ip:=",
        robot_ip,
        " ",
        "joint_limit_params:=",
        joint_limit_params,
        " ",
        "kinematics_params:=",
        kinematics_params,
        " ",
        "physical_params:=",
        physical_params,
        " ",
        "visual_params:=",
        visual_params,
        " ",
        "safety_limits:=",
        safety_limits,
        " ",
        "safety_pos_margin:=",
        safety_pos_margin,
        " ",
        "safety_k_position:=",
        safety_k_position,
        " ",
        "name:=ur",
        " ",
        "ur_type:=",
        ur_type,
        " ",
        "script_filename:=ros_control.urscript",
        " ",
        "input_recipe_filename:=rtde_input_recipe.txt",
        " ",
        "output_recipe_filename:=rtde_output_recipe.txt",
        " ",
        "prefix:=",
        prefix,
    ])

    robot_description = {
        "robot_description": robot_description_content
    }

    # ---------------------------------------------------------
    # 4. ROBOT SEMANTIC DESCRIPTION (SRDF)
    # ---------------------------------------------------------

    robot_description_semantic_content = Command([
        PathJoinSubstitution([
            FindExecutable(name="xacro")
        ]),
        " ",
        os.path.join(
            get_package_share_directory("visualisation"),
            "srdf",
            "ur.srdf.xacro",
        ),
        " ",
        "name:=ur",
        " ",
        "prefix:=",
        prefix,
    ])

    robot_description_semantic = {
        "robot_description_semantic":
            robot_description_semantic_content
    }

    # ---------------------------------------------------------
    # 5. MOVEIT KINEMATICS CONFIGURATION
    # ---------------------------------------------------------

    robot_description_kinematics = os.path.join(
        moveit_config_share,
        "config",
        "kinematics.yaml",
    )

    # ---------------------------------------------------------
    # 6. CUSTOM MANIPULATOR NODE
    # ---------------------------------------------------------

    manipulator = Node(
        package="actuation",
        executable="manipulator",
        name="manipulator",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
        ],
    )

    # ---------------------------------------------------------
    # 7. GRIPPER BRIDGE NODE
    # ---------------------------------------------------------

    # Simulated gripper (no Arduino) by default when the robot is fake;
    # override with gripper_sim:=false to drive the real magnet on the bench.
    gripper_sim = LaunchConfiguration("gripper_sim").perform(context)
    if gripper_sim == "auto":
        gripper_sim = use_fake_hardware

    gripper_bridge = Node(
        package="actuation",
        executable="gripper_bridge",
        name="gripper_bridge",
        output="screen",
        parameters=[{
            "port": LaunchConfiguration("gripper_port"),
            "baud": 115200,
            "simulate": gripper_sim == "true",
            "service_name": "/set_magnet",      # what the manipulator calls
            "state_topic": "/gripper/state",
        }],
    )

    # ---------------------------------------------------------
    # 8. RETURN LAUNCH ACTIONS
    # ---------------------------------------------------------

    return [
        # Starts the UR driver immediately
        ur_driver_launch,

        # Starts MoveIt after a short delay
        TimerAction(
            period=5.0,
            actions=[moveit_launch],
        ),

        # Starts the custom manipulator after a further delay
        TimerAction(
            period=10.0,
            actions=[manipulator],
        ),

        # Starts the gripper bridge immediately
        gripper_bridge,
    ]


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Start MoveIt's RViz (false when using the C2 control GUI)",
        ),

        DeclareLaunchArgument(
            "robot_ip",
            default_value="",
            description=(
                "UR robot IP address; leave empty to use fake hardware"
            ),
        ),

        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5e",
            choices=[
                "ur3",
                "ur3e",
                "ur5",
                "ur5e",
                "ur10",
                "ur10e",
                "ur16e",
            ],
            description="Type of Universal Robot",
        ),

        DeclareLaunchArgument(
            "prefix",
            default_value='""',
            description="Prefix for robot joint names",
        ),

        DeclareLaunchArgument(
            "safety_limits",
            default_value="true",
            description="Enable robot safety limits",
        ),

        DeclareLaunchArgument(
            "safety_pos_margin",
            default_value="0.15",
            description="Safety position margin",
        ),

        DeclareLaunchArgument(
            "safety_k_position",
            default_value="20",
            description="Safety k-position factor",
        ),

        DeclareLaunchArgument(
            "gripper_port",
            default_value="/dev/ttyACM0",
            description="Serial port of the gripper Arduino",
        ),

        DeclareLaunchArgument(
            "gripper_sim",
            default_value="auto",
            choices=["auto", "true", "false"],
            description="Simulate the gripper (auto = simulate when robot hardware is fake)",
        ),

        OpaqueFunction(function=launch_setup),
    ])
