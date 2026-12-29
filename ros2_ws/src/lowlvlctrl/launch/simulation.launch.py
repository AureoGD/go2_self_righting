
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    home = os.path.expanduser("~")
    project = os.path.join(home, "unitree_sim")

    # ---------------------------------------------------------
    # MuJoCo simulator
    # ---------------------------------------------------------

    mujoco_dir = os.path.join(
        project,
        "dependencies",
        "unitree_mujoco",
        "simulate",
        "build"
    )

    mujoco = ExecuteProcess(
        cmd=[
            "env",
            "-u", "LD_LIBRARY_PATH",
            "-u", "RMW_IMPLEMENTATION",
            "-u", "AMENT_PREFIX_PATH",
            "-u", "COLCON_PREFIX_PATH",
            "-u", "CYCLONEDDS_URI",
            "-u", "ROS_DOMAIN_ID",
            "./unitree_mujoco",
            "-r", "go2",
            "-s", "scene_terrain.xml"
        ],
        cwd=mujoco_dir,
        output="screen"
    )

    # ---------------------------------------------------------
    # Robot description
    # ---------------------------------------------------------

    package_dir = os.path.join(
        project,
        "ros2_ws",
        "src",
        "lowlvlctrl"
    )

    robot_description_file = os.path.join(
        package_dir,
        "config",
        "test_robot.urdf"
    )

    with open(robot_description_file, "r") as file:
        robot_description = file.read()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description
        }]
    )

    # ---------------------------------------------------------
    # Controller manager
    # ---------------------------------------------------------

    controllers_file = os.path.join(
        package_dir,
        "config",
        "controllers.yaml"
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[controllers_file],
        remappings=[
            ("~/robot_description", "/robot_description")
        ]
    )

    # ---------------------------------------------------------
    # LowLvlCtrl spawner (initially inactive)
    # ---------------------------------------------------------

    lowlvlctrl_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "lowlvlctrl",
            "--controller-manager",
            "/controller_manager",
            "--inactive"
        ],
        output="screen"
    )

    return LaunchDescription([

        # Start simulator
        mujoco,

        # Start robot description publisher
        robot_state_publisher,

        # Start controller manager
        controller_manager,

        # Give the controller manager time to initialize
        TimerAction(
            period=3.0,
            actions=[lowlvlctrl_spawner]
        )

    ])

