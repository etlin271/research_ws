import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # A* Path Planner
    old_astar_planner_node = Node(
        package='research_bot_navigation',
        executable='astar_with_metrics_path_planner',
        parameters=[{'use_sim_time': False}]
    )
    
    new_astar_planner_node = Node(
        package='research_bot_navigation',
        executable='new_classical_astar_with_metrics',
        parameters=[{'use_sim_time': False}]
    )

    # Pure Pursuit Follower
    pure_pursuit_node = Node(
        package='research_bot_navigation',
        executable='pure_pursuit_path_follower',
        parameters=[
            {'path_topic': '/planned_path'},
            {'cmd_vel_topic': '/diff_cont/cmd_vel'},
            {'use_sim_time': False}
        ]
    )

    return LaunchDescription([
        new_astar_planner_node,
        pure_pursuit_node,
    ])