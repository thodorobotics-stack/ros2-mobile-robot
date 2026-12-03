from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='train',
            description='RL mode: train or eval',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock',
        ),
        Node(
            package='robot_rl',
            executable='rl_nav_node',
            name='rl_nav_node',
            output='screen',
            parameters=[{
                'mode': mode,
                'use_sim_time': use_sim_time,
            }],
        ),
    ])
