"""Start the lidar map node with separate input, mapping and display settings."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package = 'ly_sensing'
    configs = {
        'input_config': 'input.yaml',
        'mapping_config': 'mapping.yaml',
        'visualization_config': 'visualization.yaml',
    }
    arguments = [
        DeclareLaunchArgument(
            name,
            default_value=PathJoinSubstitution([FindPackageShare(package), 'config', filename]),
            description=f'Path to the ROS 2 parameter file replacing {filename}',
        )
        for name, filename in configs.items()
    ]
    arguments.append(DeclareLaunchArgument('use_sim_time', default_value='false'))
    node = Node(
        package=package,
        executable='ly_sensing_node',
        name=package,
        output='screen',
        parameters=[LaunchConfiguration(name) for name in configs] + [
            {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
        ],
    )
    return LaunchDescription([*arguments, node])
