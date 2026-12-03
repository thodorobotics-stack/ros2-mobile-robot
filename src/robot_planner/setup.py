import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='User',
    maintainer_email='user@example.com',
    description='Global path planners (A* and RRT*) for 2D OccupancyGrid maps',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'global_planner_node = robot_planner.global_planner_node:main',
            'path_follower_node = robot_planner.path_follower_node:main',
        ],
    },
)
