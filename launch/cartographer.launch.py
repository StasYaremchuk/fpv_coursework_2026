from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    config_dir = str(Path(FindPackageShare('fpv_course').find('fpv_course'), 'config'))
    ardupilot_dir = FindPackageShare('ardupilot_cartographer').find('ardupilot_cartographer')
    rviz_config = str(Path(ardupilot_dir, 'rviz', 'cartographer.rviz'))

    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-configuration_directory', config_dir,
                   '-configuration_basename', 'cartographer.lua'],
        output='screen',
        remappings=[('/odom', '/odometry')],
    )
    grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        parameters=[{'use_sim_time': use_sim_time}, {'resolution': 0.05}],
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(LaunchConfiguration('map_rviz')),
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map_rviz', default_value='true'),
        cartographer_node,
        grid_node,
        rviz,
    ])
