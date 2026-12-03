from setuptools import find_packages, setup
import os
from glob import glob
package_name = 'robot_gazebo_test'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
    (
        'share/ament_index/resource_index/packages',
        ['resource/robot_gazebo_test']
    ),
    (
        'share/robot_gazebo_test',
        ['package.xml']
    ),
    (
        'share/robot_gazebo_test/urdf',
        glob('urdf/*.urdf')
    ),
    (
        'share/robot_gazebo_test/launch',
        glob('launch/*.launch.py')
    ),
],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dothopro123',
    maintainer_email='dothopro123@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
