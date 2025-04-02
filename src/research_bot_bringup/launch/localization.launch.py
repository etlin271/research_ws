import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Replace this with your actual absolute path to the map
    config_dir = get_package_share_directory('config')

    #absolute_map_path = "/home/pi/robot_ws/src/maps/my_house_map_save.yaml" #for when on the pi 
    #absolute_amcl_params_path = "/home/pi/robot_ws/src/config/amcl/amcl_params.yaml" #for when on the pi

    # absolute_map_path = "/home/ethan-lin/research_ws/src/maps/my_house_map_save.yaml" #for when on the dev machine
    # absolute_amcl_params_path = "/home/ethan-lin/research_ws/src/config/amcl/amcl_params.yaml" #for when on the dev machine

    map_path = LaunchConfiguration('map_path', 
                                    default=os.path.join(config_dir, 'maps', 'trial_one_map_save.yaml'))
    amcl_params_path = LaunchConfiguration('amcl_path', 
                                    default=os.path.join(config_dir, 'amcl', 'amcl_params.yaml'))

    map_path = LaunchConfiguration('map_path', default=map_path)
    amcl_params_path = LaunchConfiguration('amcl_params_path', default=amcl_params_path)
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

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
