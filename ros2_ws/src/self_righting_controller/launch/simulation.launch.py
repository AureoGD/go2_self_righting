"""Unitree simulator with the robot upside down, lvlctrl and the self-righting.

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
    urdf = os.path.join(get_package_share_directory("unitree_description"), "urdf", "go2.urdf")
    lvlctrl = os.path.join(get_package_share_directory("lvlctrl"), "config")

    # The simulator uses its own DDS library, not the one of ROS.
    mujoco = ExecuteProcess(
        cmd=["env", "-u", "LD_LIBRARY_PATH", "-u", "CYCLONEDDS_URI",
             "./unitree_mujoco", "-r", "go2", "-s", scene],
        cwd=simulator, output="screen")

    with open(os.path.join(lvlctrl, "test_robot.urdf")) as file:
        robot_description = file.read()

    return LaunchDescription([
        mujoco,
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="controller_manager", executable="ros2_control_node", output="screen",
             parameters=[os.path.join(lvlctrl, "controllers.yaml")],
             remappings=[("~/robot_description", "/robot_description")]),
        Node(package="self_righting_controller", executable="self_righting_controller",
             arguments=[urdf], output="screen"),
        # lvlctrl moves the motors as soon as it is active
        TimerAction(period=3.0, actions=[
            Node(package="controller_manager", executable="spawner",
                 arguments=["lvlctrl", "--controller-manager", "/controller_manager"],
                 output="screen")]),
    ])
