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
        executable='astar_inflated_distance_heuristic_path_planner',
        # executable='improved_astar_with_metrics',
        parameters=[{'use_sim_time': True}]
    )

    # Pure Pursuit Follower
    pure_pursuit_node = Node(
        package='research_bot_navigation',
        executable='pure_pursuit_path_follower',
        parameters=[
            {'use_sim_time': True}
        ]
    )

    # Local Avoidance Node
    local_avoidance = Node(
        package='research_bot_navigation',
        executable='local_avoidance',       
        name='local_avoidance',
        parameters=[
            {'use_sim_time': True},
            # override defaults here if you want
            # {'max_linear_speed': 0.5},
            # {'lookahead_distance': 0.7},
        ],
        output='screen'
    )

    vfh_local_avoidance = Node(
        package='research_bot_navigation',
        executable='vfh_local_avoidance',       
        name='vfh_local_avoidance',
        parameters=[
            {'use_sim_time': True},
            # override defaults here if you want
            # {'max_linear_speed': 0.5},
            # {'lookahead_distance': 0.7},
        ],
        output='screen'
    )

    vfh_local_avoidance_two = Node(
        package='research_bot_navigation',
        executable='vfh_controller',       
        name='vfh_local_avoidance_two',
        parameters=[
            {'use_sim_time': True},
        ],
        output='screen'
    )

    apf_controller = Node(
        package='research_bot_navigation',
        executable='apf_controller',       
        name='apf_controller',
        parameters=[
            {'use_sim_time': True},
        ],
        output='screen'
    )

    fgm_controller = Node(
        package='research_bot_navigation',
        executable='fgm_controller',
        name='fgm_controller',
        parameters=[
            {'use_sim_time': True},
        ],
        output='screen'
    )

    # RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz_config_path', default_value=rviz_config_path),
        astar_planner_node,
        pure_pursuit_node,
        # local_avoidance,
        # vfh_local_avoidance,
        # apf_controller,
        fgm_controller,
        rviz_node
    ])