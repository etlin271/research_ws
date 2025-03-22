from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import Command
from launch_ros.substitutions import FindPackageShare  # Correct import
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os

def generate_launch_description():
    # Declare paths
    urdf_path = os.path.join(
        FindPackageShare('research_bot_description').find('research_bot_description'),
        'urdf', 'research_project.urdf.xacro'
    )
    rviz_config_path = os.path.join(
        FindPackageShare('my_robot_bringup').find('my_robot_bringup'),
        'rviz', 'urdf_config.rviz'
    )
    world_path = os.path.join(
        FindPackageShare('research_bot_bringup').find('research_bot_bringup'),
        'worlds', 'obstacles.world'
    )

    return LaunchDescription([
        # Robot State Publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[
                {'robot_description': Command(['xacro ', urdf_path])},
                {'use_sim_time': True}
            ]
        ),

        # Launch Gazebo
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(FindPackageShare('gazebo_ros').find('gazebo_ros'), 'launch', 'gazebo.launch.py')
            ]),
            launch_arguments={'world': world_path}.items()
        ),

        # Spawn the robot in Gazebo
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-topic', 'robot_description', '-entity', 'research_project'],
            parameters=[{'use_sim_time': True}]
        ),

        # Launch RViz
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', rviz_config_path],
            parameters=[{'use_sim_time': True}]
        )
    ])