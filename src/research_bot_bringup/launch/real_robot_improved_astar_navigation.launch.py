import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Define package share directories
    robot_bringup_pkg_dir = get_package_share_directory('research_bot_bringup')

    # Define paths using LaunchConfiguration
    rviz_config_path = LaunchConfiguration('rviz_config_path', default=os.path.join(robot_bringup_pkg_dir, 'rviz', 'improved_astar_navigation_config.rviz'))

    # A* Path Planner
    astar_planner_node = Node(
        package='research_bot_navigation',
        # executable='astar_inflated_path_planner',
        # executable='astar_inflated_smoothed_path_planner',
        executable='improved_astar_with_metrics_path_planner',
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

    # RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': False}]
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz_config_path', default_value=rviz_config_path),
        astar_planner_node,
        pure_pursuit_node,
        apf_controller,
        rviz_node
    ])