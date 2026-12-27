from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    side_length = DeclareLaunchArgument(
        'side_length',
        default_value='0.5',
        description='Square side length in meters'
    )

    client = Node(
        package='burger_control',
        executable='square_client',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'side_length': ParameterValue(
                LaunchConfiguration('side_length'),
                value_type=float
            )
        }]
    )

    return LaunchDescription([
        side_length,
        client
    ])