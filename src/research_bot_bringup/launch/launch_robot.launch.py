import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch_ros.actions import Node

def generate_launch_description():
    research_bot_description_dir = get_package_share_directory('research_bot_description')
    config_dir = get_package_share_directory('config')

    urdf_path = LaunchConfiguration('urdf_path', 
                                  default=os.path.join(research_bot_description_dir, 'urdf', 'research_project.urdf.xacro'))
    controller_config_path = LaunchConfiguration('controller_config_path', 
                                               default=os.path.join(config_dir, 'controllers', 'my_controllers.yaml'))

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {'robot_description': Command(['xacro ', urdf_path])},
            {'use_sim_time': False}
        ]
    )

    # Robot description with delay
    robot_description = Command(['ros2 param get --hide-type /robot_state_publisher robot_description'])

    # Controller Manager and dependent nodes wrapped in TimerAction
    delayed_actions = TimerAction(
        period=3.0,  # 3 second delay after robot_state_publisher starts
        actions=[
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=[{'robot_description': robot_description},
                           controller_config_path]
            )
        ]
    )

    # Get the controller_manager node from delayed_actions for event handlers
    controller_manager = delayed_actions.actions[0]

    # Diff Drive Controller Spawner
    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner.py",
        arguments=["diff_cont"],
    )

    delayed_diff_drive_spawner = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=controller_manager,
            on_start=[diff_drive_spawner],
        )
    )

    # Joint Broadcaster Spawner
    joint_broad_spawner = Node(
        package="controller_manager",
        executable="spawner.py",
        arguments=["joint_broad"],
    )

    delayed_joint_broad_spawner = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=controller_manager,
            on_start=[joint_broad_spawner],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'urdf_path',
            default_value=urdf_path,
            description='Path to URDF file'
        ),
        DeclareLaunchArgument(
            'controller_config_path',
            default_value=controller_config_path,
            description='Path to controller configuration file'
        ),
        robot_state_publisher_node,
        delayed_actions,
        delayed_diff_drive_spawner,
        delayed_joint_broad_spawner
    ])