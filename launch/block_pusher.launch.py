"""
launch/block_pusher.launch.py
Launches:
  1. Gazebo with grid_world.world
  2. robot_state_publisher  (for TF)
  3. spawn_entity           (drops the URDF robot into Gazebo)
  4. push_planner node
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    pkg_share   = get_package_share_directory('block_pusher')
    gazebo_ros  = get_package_share_directory('gazebo_ros')

    world_file  = os.path.join(pkg_share, 'worlds', 'grid_world.world')
    urdf_file   = os.path.join(pkg_share, 'urdf',   'robot.urdf')

    # ── 1. Gazebo ────────────────────────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file, 'verbose': 'false'}.items(),
    )

    # ── 2. Robot state publisher (publishes /robot_description + TF) ─────────
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen',
    )

    # ── 3. Spawn robot into Gazebo at grid position (1, 1) ───────────────────
    #    The robot starts at intersection (1,1) facing +X
    # Spawn robot - delayed 35s to let Gazebo plugins load first
    spawn = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                name='spawn_robot',
                arguments=[
                    '-entity',        'cube_robot',
                    '-topic',         '/robot_description',
                    '-x', '1.0',
                    '-y', '1.0',
                    '-z', '0.1',
                    '-Y', '0.0',
                    '-spawn_service_timeout', '60',
                ],
                output='screen',
            )
        ],
    )

    # Planner starts 15s after spawn
    planner = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='block_pusher',
                executable='push_planner.py',
                name='push_planner',
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        gazebo,
        rsp,
        spawn,
        planner,
    ])
