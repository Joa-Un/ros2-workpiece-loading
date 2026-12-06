
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    controller_config = PathJoinSubstitution(
        [
            FindPackageShare("workpiece_bringup"),
            "config",
            "franka_controllers_apf.yaml",
        ]
    )

    world_file = os.path.join(
        get_package_share_directory("workpiece_bringup"),
        "worlds",
        "workpiece_loading_world.sdf",
    )

    rviz_config = PathJoinSubstitution(
        [FindPackageShare("franka_description"), "config", "config.rviz"]
    )

    robot_description_xacro = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("franka_description"),
                    "urdf",
                    "effort_fr3_arm.urdf.xacro",
                ]
            ),
            " ",
            "sim_ignition:=true",
            " ",
            "end_effector:=gripper",
            " ",
            "simulation_controllers:=",
            controller_config,
            " ",
            "effort_commands:=true",
        ]
    )

    robot_description = {"robot_description": robot_description_xacro}

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"use_sim_time": True}, robot_description],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments={"gz_args": f"-r -v 1 {world_file}"}.items(),
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-string",
            robot_description_xacro,
            "-name",
            "fr3_arm",
            "-allow_renaming",
            "true",
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    # Start potential-field controller active.
    potential_field_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "potential_field_controller",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    # Load admittance controller inactive.
    admittance_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "admittance_controller",
            "--inactive",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )
    # Publish a single home goal after the controllers have started.
    home_goal_publisher = ExecuteProcess(
        cmd=[
            "ros2",
            "topic",
            "pub",
            "--once",
            "/goal_pose",
            "geometry_msgs/msg/PoseStamped",
            (
                "{header: {frame_id: base}, "
                "pose: {position: {x: 0.342, y: -0.216, z: 1.147}, "
                "orientation: {x: 1.0, y: 0.013, z: -0.014, w: -0.019}}}"
            ),
        ],
        output="screen",
    )

    # Start APF after joint-state broadcaster.
    spawn_apf_after_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[potential_field_controller_spawner],
        )
    )

    # Load admittance after APF.
    spawn_admittance_after_apf = RegisterEventHandler(
        OnProcessExit(
            target_action=potential_field_controller_spawner,
            on_exit=[admittance_controller_spawner],
        )
    )

    spawn_gripper_after_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[gripper_controller_spawner],
        )
    )
    # Publish home goal after both controllers have been loaded.
    publish_home_after_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=admittance_controller_spawner,
            on_exit=[home_goal_publisher],
        )
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1"),
            SetEnvironmentVariable("IGN_GAZEBO_VERBOSE", "1"),

            robot_state_publisher,
            gazebo,
            spawn_robot,
            rviz,

            spawn_apf_after_broadcaster,
            spawn_admittance_after_apf,
            spawn_gripper_after_broadcaster,
            publish_home_after_controllers,

            joint_state_broadcaster_spawner,
        ]
    )
