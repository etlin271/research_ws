import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # A* Path Planner
    old_improved_astar_planner_node = Node(
        package='research_bot_navigation',
        executable='improved_astar_with_metrics_path_planner',
        parameters=[
            {'use_sim_time': False}
        ]
    )

    new_improved_astar_planner_node = Node(
        package='research_bot_navigation',
        executable='new_improved_astar_with_metrics',
        parameters=[
            {'use_sim_time': False}
        ]
    )

    # Pure Pursuit Follower
    pure_pursuit_node = Node(
        package='research_bot_navigation',
        executable='pure_pursuit_path_follower',
        parameters=[
            {'path_topic': '/planned_path'},
            {'cmd_vel_topic': '/desired_vel'},
            {'use_sim_time': False}
        ]
    )

    apf_controller = Node(
        package='research_bot_navigation',
        executable='apf_controller',
        name='apf_controller',
        parameters=[
            {'use_sim_time': False},
            {'cmd_vel_topic': '/diff_cont/cmd_vel'},  
        ],
    ) 

    fgm_controller = Node(
        package='research_bot_navigation',  
        executable='fgm_controller',
        name='fgm_controller',
        parameters=[
            {'cmd_vel_topic': '/diff_cont/cmd_vel'},
            {'use_sim_time': False}
        ]
    )

    pure_pursuit_ftg_controller = Node(
        package='research_bot_navigation',
        executable='pure_pursuit_ftg_controller',
        name='pure_pursuit_ftg_controller',
        parameters=[
            {'use_sim_time': False}
        ]
    )


    return LaunchDescription([
        new_improved_astar_planner_node,
        pure_pursuit_ftg_controller,
        # fair setup (classical A* + pure pursuit + APF):
        # astar_planner_node,
        # pure_pursuit_node,
        # apf_controller,
        # fgm_controller
    ])