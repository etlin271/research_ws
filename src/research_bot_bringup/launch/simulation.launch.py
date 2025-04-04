import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Define package share directories
    robot_pkg_dir = get_package_share_directory('research_bot_description')
    robot_bringup_dir = get_package_share_directory('research_bot_bringup')
    config_dir = get_package_share_directory('config')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    # Define paths using LaunchConfiguration
    urdf_path = LaunchConfiguration('urdf_path', default=os.path.join(robot_pkg_dir, 'urdf', 'research_project.urdf.xacro'))
    gazebo_config_path = LaunchConfiguration('gazebo_config_path', default=os.path.join(config_dir, 'gz_bridge', 'gz_bridge.yaml'))
    world_path = LaunchConfiguration('world_path', default=os.path.join(robot_bringup_dir, 'worlds', 'bigger_obstacles_world.sdf'))

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': Command(['xacro ', urdf_path])}, {'use_sim_time': True}]
    )

    # ROS-Gazebo Bridge
    ros_gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': gazebo_config_path}, {'use_sim_time': True}]
    )

    # Gazebo Sim
    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')]),
        launch_arguments={'gz_args': [world_path, ' -r']}.items()
    )

    # Gazebo Spawn
    gazebo_spawn_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description'],
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        DeclareLaunchArgument('urdf_path', default_value=urdf_path),
        DeclareLaunchArgument('gazebo_config_path', default_value=gazebo_config_path),
        DeclareLaunchArgument('world_path', default_value=world_path),
        robot_state_publisher_node,
        ros_gz_bridge_node,
        gz_sim_launch,
        gazebo_spawn_node
    ])