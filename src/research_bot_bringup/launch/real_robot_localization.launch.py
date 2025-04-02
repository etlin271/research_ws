import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Replace this with your actual absolute path to the map
    #absolute_map_path = "/home/pi/robot_ws/src/maps/my_house_map_save.yaml" #for when on the pi 
    #absolute_amcl_params_path = "/home/pi/robot_ws/src/config/amcl/amcl_params.yaml" #for when on the pi

    absolute_map_path = "/home/ethan-lin/research_ws/src/maps/my_house_map_save.yaml" #for when on the dev machine
    absolute_amcl_params_path = "/home/ethan-lin/research_ws/src/config/amcl/amcl_params.yaml" #for when on the dev machine

    map_path = LaunchConfiguration('map_path', default=absolute_map_path)
    amcl_params_path = LaunchConfiguration('amcl_params_path', default=absolute_amcl_params_path)
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # Nav2 Map Server
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[{'yaml_filename': map_path}, {'use_sim_time': use_sim_time}],
        output='screen'
    )

    # AMCL
    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        parameters=[amcl_params_path, {'use_sim_time': use_sim_time}],
        output='screen'
    )

    # Lifecycle Manager for localization nodes
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server', 'amcl']
        }]
    )

    return LaunchDescription([
        DeclareLaunchArgument('map_path', default_value=map_path),
        DeclareLaunchArgument('nav2_params_path', default_value=amcl_params_path),
        DeclareLaunchArgument('use_sim_time', default_value=use_sim_time),
        map_server_node,
        amcl_node,
        lifecycle_manager_node
    ])
