from pathlib import Path

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_dir = FindPackageShare('ardupilot_gz_bringup').find('ardupilot_gz_bringup')
    course_dir = FindPackageShare('fpv_course').find('fpv_course')
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(bringup_dir, 'launch', 'iris_maze.launch.py'))),
        launch_arguments={'lidar_dim': '2', 'rviz': 'false'}.items(),
    )
    cartographer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(course_dir, 'launch', 'cartographer.launch.py'))),
    )
    return LaunchDescription([
        SetEnvironmentVariable('GZ_VERSION', 'harmonic'),
        simulation,
        cartographer,
    ])
