"""显式启动全局先验差分；原三维建图入口保持独立。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    configs = {'input_config': 'input.yaml', 'mapping_config': 'mapping.yaml',
               'visualization_config': 'visualization.yaml',
               'dynamic_config': 'dynamic_obstacles.yaml'}
    args = [DeclareLaunchArgument(k, default_value=PathJoinSubstitution(
        [FindPackageShare('ly_sensing'), 'config', v])) for k, v in configs.items()]
    args.append(DeclareLaunchArgument('use_sim_time', default_value='false'))
    node = Node(package='ly_sensing', executable='dynamic_obstacles_node', name='ly_sensing',
                output='screen', parameters=[LaunchConfiguration(k) for k in configs] + [{
                    'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                }])
    return LaunchDescription([*args, node])
