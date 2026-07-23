import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    pkg_path   = get_package_share_directory('robot_description')
    urdf_file  = os.path.join(pkg_path, 'urdf', 'robot.urdf')
    world_file = os.path.join(pkg_path, 'worlds', 'world1.world')

    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    return LaunchDescription([
        ExecuteProcess(
            cmd=['gazebo', '--verbose', world_file,
                 '-s', 'libgazebo_ros_factory.so'],
            output='screen'),

        Node(package='robot_state_publisher',
             executable='robot_state_publisher',
             parameters=[{'robot_description': robot_desc}]),

        Node(package='gazebo_ros',
             executable='spawn_entity.py',
             arguments=['-entity', 'diff_robot',
                        '-topic', 'robot_description',
                        '-x', '1.0', '-y', '0.0',
                        '-z', '0.1', '-Y', '0.0'],
             output='screen'),

        # Global planner — publishes /local_goal via A*
        Node(package='robot_controller',
             executable='global_planner_node', output='screen'),

        # Fuzzy PID follows /local_goal, publishes /pid_cmd_vel
        Node(package='robot_controller',
             executable='fuzzy_node', output='screen'),

        # Avoidance sits between fuzzy and robot
        Node(package='robot_controller',
             executable='avoidance_node', output='screen'),

        Node(package='robot_controller',
             executable='logger_node',
             parameters=[{'run_label': 'Fuzzy_PID'}],
             output='screen'),

        Node(package='robot_controller',
             executable='viz_node', output='screen'),
    ])
