import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    package_dir = get_package_share_directory('burger_control')

    launch_dir = os.path.join(package_dir, 'launch')

    side_length = DeclareLaunchArgument(
        'side_length',
        default_value='0.5',
        description='Square side length in meters'
    )

    obstacle_threshold = DeclareLaunchArgument(
        'obstacle_threshold',
        default_value='0.35',
        description='Obstacle detection distance in meters'
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'simulation.launch.py')
        ),
        launch_arguments={
            'obstacle_threshold': LaunchConfiguration(
                'obstacle_threshold'
            )
        }.items()
    )

    square = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'square.launch.py')
        ),
        launch_arguments={
            'side_length': LaunchConfiguration('side_length')
        }.items()
    )

    return LaunchDescription([
        side_length,
        obstacle_threshold,
        simulation,
        square
    ])