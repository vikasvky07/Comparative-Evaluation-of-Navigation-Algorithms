import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    pkg_path = get_package_share_directory('robot_description')
    urdf_file = os.path.join(pkg_path, 'urdf', 'robot.urdf')
    world_file = os.path.join(pkg_path, 'worlds', 'world1.world')

    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    return LaunchDescription([

        # Start Gazebo
        ExecuteProcess(
            cmd=['gazebo', '--verbose', world_file,
                 '-s', 'libgazebo_ros_factory.so'],
            output='screen'
        ),

        # Robot state publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}]
        ),

        # Spawn robot
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-entity', 'diff_robot',
                '-topic', 'robot_description',
                '-x', '1.0',
                '-y', '0.0',
                '-z', '0.1',
                '-Y', '0.0'
            ],
            output='screen'
        ),

        # Error node
        Node(
            package='robot_controller',
            executable='error_node',
            output='screen'
        ),

        # PID node
        Node(
            package='robot_controller',
            executable='pid_node',
            output='screen'
        ),

        # Avoidance node
        Node(
            package='robot_controller',
            executable='avoidance_node',
            output='screen'
        ),
      
        # Logger node
        Node(
            package='robot_controller',
            executable='logger_node',
            parameters=[{'run_label': 'Fuzzy_PID'}],
            output='screen'
        ),
        Node(
            package='robot_controller',
            executable='viz_node',
            output='screen'
),
    ])