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
    maintainer_email='ethan;in799@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'research_bot_navigation_node = research_bot_navigation.research_bot_navigation_node:main',
            'research_bot_navigation_with_astar_node = research_bot_navigation.research_bot_navigation_with_astar_node:main',
            'research_bot_navigation_with_inflation_node = research_bot_navigation.research_bot_navigation_with_inflation_node:main',
        ],
    },
)
