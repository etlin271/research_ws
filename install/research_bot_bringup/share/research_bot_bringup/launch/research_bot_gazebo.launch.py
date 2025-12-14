import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Define package share directories
    research_bot_description_dir = get_package_share_directory('research_bot_description')
    research_bot_bringup_dir = get_package_share_directory('research_bot_bringup')
    config_dir = get_package_share_directory('config')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    # Define paths using LaunchConfiguration for variables
    urdf_path = LaunchConfiguration('urdf_path', default=os.path.join(research_bot_description_dir, 'urdf', 'research_project.urdf.xacro'))
    gazebo_config_path = LaunchConfiguration('gazebo_config_path', default=os.path.join(config_dir, 'gz_bridge', 'gz_bridge.yaml'))
    rviz_config_path = LaunchConfiguration('rviz_config_path', default=os.path.join(research_bot_description_dir, 'rviz', 'urdf_config_with_laser.rviz'))
    world_path = LaunchConfiguration('world_path', default=os.path.join(research_bot_bringup_dir, 'worlds', 'bigger_obstacles_world.sdf'))

    # Robot State Publisher node
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {'robot_description': Command(['xacro ', urdf_path])},
            {'use_sim_time': True}
        ]
    )

    # ROS-Gazebo Bridge node
    ros_gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[
            {'config_file': gazebo_config_path},
            {'use_sim_time': True}
        ]
    )

    # Include Gazebo Sim launch file
    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')]),
        launch_arguments={'gz_args': [world_path, ' -r']}.items()
    )

    # Spawn the robot in Gazebo
    gazebo_spawn_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description'],
        parameters=[
            {'use_sim_time': True}
        ]
    )

    # RViz2 node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': True}]
    )

    # Return the launch description
    return LaunchDescription([
        # Declare launch arguments
        DeclareLaunchArgument('urdf_path', default_value=urdf_path, description='Path to URDF/Xacro file'),
        DeclareLaunchArgument('gazebo_config_path', default_value=gazebo_config_path, description='Path to Gazebo bridge config'),
        DeclareLaunchArgument('rviz_config_path', default_value=rviz_config_path, description='Path to RViz config file'),
        DeclareLaunchArgument('world_path', default_value=world_path, description='Path to Gazebo world file'),
        # Nodes and includes
        robot_state_publisher_node,
        ros_gz_bridge_node,
        gz_sim_launch,
        gazebo_spawn_node,
        rviz_node
    ])