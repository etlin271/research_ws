import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Package share directory
    bringup_dir = get_package_share_directory('research_bot_bringup')
    # nav_pkg_dir = get_package_share_directory('research_bot_navigation')

    # Default RViz config
    rviz_config_path = LaunchConfiguration(
        'rviz_config_path',
        default=os.path.join(bringup_dir, 'rviz', 'improved_astar_navigation_config.rviz')
    )

    # Path to DWA params
    dwa_params = LaunchConfiguration(
        'dwa_params',
        default=os.path.join(bringup_dir, 'config', 'dwa_params.yaml')
    )


    # A* Path Planner
    astar_planner_node = Node(
        package='research_bot_navigation',
        executable='astar_inflated_distance_heuristic_path_planner',
        name='astar_planner',
        parameters=[
            {'use_sim_time': True}
        ],
        output='screen'
    )

    # DWA Controller Node
    dwa_node = Node(
        package='research_bot_navigation',
        executable='dwa_path_follower',
        name='dwa_controller',
        parameters=[
            # dwa_params,
            {'use_sim_time': True}
        ],
        output='screen'
    )

    # RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        parameters=[{'use_sim_time': True}],
        arguments=['-d', rviz_config_path],
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz_config_path',
            default_value=rviz_config_path
        ),
        astar_planner_node,
        dwa_node,
        rviz_node
    ])
