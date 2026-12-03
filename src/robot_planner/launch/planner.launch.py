import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_planner = get_package_share_directory('robot_planner')
    rviz_config_file = os.path.join(pkg_planner, 'config', 'planner_rviz.rviz')

    planner_type = LaunchConfiguration('planner_type')
    map_yaml = LaunchConfiguration('map_yaml')
    inflation_radius = LaunchConfiguration('inflation_radius')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    use_follower = LaunchConfiguration('use_follower')

    return LaunchDescription([
        DeclareLaunchArgument(
            'planner_type',
            default_value='astar',
            description='Global planner algorithm: astar or rrt_star',
        ),
        DeclareLaunchArgument(
            'map_yaml',
            default_value='',
            description='Optional path to map .yaml file; if empty, subscribes to /map',
        ),
        DeclareLaunchArgument(
            'inflation_radius',
            default_value='0.28',
            description='Obstacle inflation radius in meters',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 with Path and Map displays',
        ),
        DeclareLaunchArgument(
            'use_follower',
            default_value='true',
            description='Launch path_follower_node to drive robot along /plan',
        ),
        Node(
            package='robot_planner',
            executable='global_planner_node',
            name='global_planner_node',
            output='screen',
            parameters=[{
                'planner_type': planner_type,
                'map_yaml': map_yaml,
                'inflation_radius': inflation_radius,
                'use_sim_time': use_sim_time,
            }],
        ),
        Node(
            package='robot_planner',
            executable='path_follower_node',
            name='path_follower_node',
            output='screen',
            condition=IfCondition(use_follower),
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(use_rviz),
            arguments=['-d', rviz_config_file],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
