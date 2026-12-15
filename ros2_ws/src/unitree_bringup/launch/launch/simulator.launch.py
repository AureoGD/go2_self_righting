
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    simulator_dir = os.path.expanduser(
        '~/unitree_sim/dependencies/unitree_mujoco/simulate'
    )

    simulator_executable = os.path.join(
        simulator_dir, 'build', 'unitree_mujoco'
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'robot',
            default_value='go2'
        ),

        DeclareLaunchArgument(
            'scene',
            default_value='scene_terrain.xml'
        ),

        DeclareLaunchArgument(
            'domain_id',
            default_value='1'
        ),

        DeclareLaunchArgument(
            'network_interface',
            default_value='lo'
        ),

        ExecuteProcess(
            cmd=[
                'env',
                '-u', 'LD_LIBRARY_PATH',
                simulator_executable,
                '-r', LaunchConfiguration('robot'),
                '-s', LaunchConfiguration('scene'),
                '-i', LaunchConfiguration('domain_id'),
                '-n', LaunchConfiguration('network_interface'),
            ],
            cwd=simulator_dir,
            output='screen',
        ),
    ])
