import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get package share directories
    research_bot_description_dir = get_package_share_directory('research_bot_description')
    research_bot_bringup_dir = get_package_share_directory('research_bot_bringup')
    config_dir = get_package_share_directory('config')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    # Define paths using os.path.join
    urdf_path = LaunchConfiguration('urdf_path', default=os.path.join(research_bot_description_dir, 'urdf', 'research_project.urdf.xacro'))
    rviz_config_path = LaunchConfiguration('rviz_config_path', default=os.path.join(research_bot_bringup_dir, 'rviz', 'urdf_config.rviz'))
    world_path = os.path.join(research_bot_bringup_dir, 'worlds', 'empty.world')
    gz_sim_launch_path = os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')

    # Robot State Publisher node with use_sim_time
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {'robot_description': Command(['xacro ', urdf_path])},
            {'use_sim_time': True}
        ]
    )

    # joint_state_publisher_node = Node(
    #     package='joint_state_publisher',
    #     executable='joint_state_publisher',
    #     parameters=[
    #         {'use_sim_time': True}
    #     ]
    # )

    # Include Gazebo Sim launch file
    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([gz_sim_launch_path]),
        launch_arguments={'gz_args': world_path}.items()
    )

    # Gazebo entity spawner node
    gazebo_spawn_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description']
    )
    
    bridge_params = os.path.join(config_dir, 'gz_bridge', 'gz_bridge.yaml')
    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[
            '--ros-args',
            '-p',
            f'config_file:={bridge_params}',
        ]
    )

    # RViz2 node with use_sim_time
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=[rviz_config_path],
        parameters=[{'use_sim_time': True}]
    )

    # Return the launch description
    return LaunchDescription([
        robot_state_publisher_node,
        # joint_state_publisher_node,
        gz_sim_launch,
        gazebo_spawn_node,
        rviz_node,
        ros_gz_bridge
    ])