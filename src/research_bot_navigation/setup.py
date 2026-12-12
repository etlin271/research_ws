from setuptools import find_packages, setup

package_name = 'research_bot_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ethan-lin',
    maintainer_email='151883467+etlin271@users.noreply.github.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'research_bot_navigation_node = research_bot_navigation.research_bot_navigation_node:main',
            'astar_path_planner = research_bot_navigation.astar_path_planner:main',
            'astar_inflated_path_planner = research_bot_navigation.astar_inflated_path_planner:main',
            'astar_inflated_smoothed_path_planner = research_bot_navigation.astar_inflated_smoothed_path_planner:main',
            'astar_inflated_distance_heuristic_path_planner = research_bot_navigation.astar_inflated_distance_heuristic_path_planner:main',
            'astar_with_metrics_path_planner = research_bot_navigation.astar_with_metrics_path_planner:main',
            'improved_astar_with_metrics_path_planner = research_bot_navigation.improved_astar_with_metrics_path_planner:main',
            'pure_pursuit_path_follower = research_bot_navigation.pure_pursuit_path_follower:main',
            'apf_controller = research_bot_navigation.apf_controller:main',
            'fgm_controller = research_bot_navigation.fgm_controller:main',
            'pure_pursuit_ftg_controller = research_bot_navigation.pure_pursuit_ftg_controller:main',
            'new_improved_astar_with_metrics = research_bot_navigation.new_improved_astar_with_metrics:main',
            'new_classical_astar_with_metrics = research_bot_navigation.new_classical_astar_with_metrics:main'
        ],
    },
)
