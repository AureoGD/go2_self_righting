"""Unitree simulator with the robot upside down, lowlvlctrl and the self-righting.

    ros2 launch self_righting_controller simulation.launch.py
    ros2 service call /self_righting_controller/start std_srvs/srv/Trigger
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    project = os.path.expanduser("~/unitree_sim")
    simulator = os.path.join(project, "dependencies/unitree_mujoco/simulate/build")
    scene = os.path.join(
        project, "ros2_ws/install/self_righting_sim/share/self_righting_sim/go2_fallen.xml")
    config = os.path.join(get_package_share_directory("self_righting_controller"), "config")
    lowlvlctrl = os.path.join(get_package_share_directory("lowlvlctrl"), "config")

    # The simulator uses its own DDS library, not the one of ROS.
    mujoco = ExecuteProcess(
        cmd=["env", "-u", "LD_LIBRARY_PATH", "-u", "CYCLONEDDS_URI",
             "./unitree_mujoco", "-r", "go2", "-s", scene],
        cwd=simulator, output="screen")

    with open(os.path.join(lowlvlctrl, "test_robot.urdf")) as file:
        robot_description = file.read()

    return LaunchDescription([
        mujoco,
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="controller_manager", executable="ros2_control_node", output="screen",
             parameters=[os.path.join(lowlvlctrl, "controllers.yaml"),
                         os.path.join(config, "controllers.yaml")],
             remappings=[("~/robot_description", "/robot_description")]),
        # The robot holds its position as soon as the two are active
        TimerAction(period=3.0, actions=[
            Node(package="controller_manager", executable="spawner",
                 arguments=["lowlvlctrl", "self_righting_controller",
                            "--controller-manager", "/controller_manager"],
                 output="screen")]),
    ])
