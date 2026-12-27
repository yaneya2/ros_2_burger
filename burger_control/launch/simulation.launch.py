import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    burger_dir = get_package_share_directory('burger_control')
    gazebo_dir = get_package_share_directory('turtlebot3_gazebo')

    rviz_config = os.path.join(
        burger_dir,
        'rviz',
        'burger.rviz'
    )

    model = SetEnvironmentVariable(
        name='TURTLEBOT3_MODEL',
        value='burger'
    )

    obstacle_threshold = DeclareLaunchArgument(
        'obstacle_threshold',
        default_value='0.35',
        description='Obstacle detection distance in meters'
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                gazebo_dir,
                'launch',
                'turtlebot3_world.launch.py'
            )
        )
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{
            'use_sim_time': True
        }]
    )

    server = Node(
        package='burger_control',
        executable='go_to_target_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'obstacle_threshold': ParameterValue(
                LaunchConfiguration('obstacle_threshold'),
                value_type=float
            )
        }]
    )

    return LaunchDescription([
        model,
        obstacle_threshold,
        gazebo,
        rviz,
        server
    ])