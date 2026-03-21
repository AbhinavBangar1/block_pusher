import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('block_pusher')
    launch_file_dir = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    world_file = os.path.join(pkg_share, 'worlds', 'grid_world.world')

    set_model = SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger')

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world_file}.items()
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py'))
    )

    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # Delay spawn until gzserver is fully ready
    spawn_turtlebot_cmd = TimerAction(
        period=8.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_file_dir, 'spawn_turtlebot3.launch.py')),
            launch_arguments={
                'x_pose': '1.0',
                'y_pose': '1.0',
                'z_pose': '0.01'
            }.items()
        )]
    )

    # Delay planner until robot is spawned and topics are live
    planner_node = TimerAction(
        period=15.0,
        actions=[Node(
            package='block_pusher',
            executable='push_planner',
            name='push_planner',
            output='screen'
        )]
    )

    return LaunchDescription([
        set_model,
        gzserver_cmd,
        gzclient_cmd,
        robot_state_publisher_cmd,
        spawn_turtlebot_cmd,   # starts at t=8s
        planner_node,          # starts at t=15s
    ])

# """
# launch/block_pusher.launch.py
# ─────────────────────────────
# Launches (in order):
#   1. Gazebo  – loads grid_world.world
#   2. robot_state_publisher  – publishes /robot_description + TF
#   3. spawn_entity  (t+5 s) – drops URDF robot into Gazebo at (1, 1)
#   4. push_planner  (t+12 s) – starts block-push logic after robot settles

# Timing notes
# ────────────
# • Gazebo + plugins need ~4–5 s to be ready for /spawn_entity.
# • The robot needs ~2–3 s after spawn to settle on the ground before
#   the planner starts sending velocity commands.
# """
