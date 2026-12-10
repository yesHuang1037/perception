"""显式启动全局先验差分；原三维建图入口保持独立。"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def resolve_prior(context):
    path = Path(LaunchConfiguration("dynamic_config").perform(context))
    config = yaml.safe_load(path.read_text())
    dynamic = config["/**"]["ros__parameters"]["dynamic"]
    prior = dynamic.get("prior_pcd", "")
    overrides = {}
    if dynamic.get("difference_enabled", True) and isinstance(prior, str) and prior.startswith("package://"):
        package, relative = prior[len("package://"):].split("/", 1)
        overrides["dynamic.prior_pcd"] = str(
            Path(get_package_share_directory(package)) / relative)
    configs = ("input_config", "mapping_config", "visualization_config", "dynamic_config")
    return [Node(package="ly_sensing", executable="dynamic_obstacles_node", name="ly_sensing",
                 output="screen", parameters=[LaunchConfiguration(k) for k in configs] + [
                     overrides, {"use_sim_time": ParameterValue(
                         LaunchConfiguration("use_sim_time"), value_type=bool)}])]


def generate_launch_description():
    configs = {'input_config': 'input.yaml', 'mapping_config': 'mapping.yaml',
               'visualization_config': 'visualization.yaml',
               'dynamic_config': 'dynamic_obstacles.yaml'}
    args = [DeclareLaunchArgument(k, default_value=PathJoinSubstitution(
        [FindPackageShare('ly_sensing'), 'config', v])) for k, v in configs.items()]
    args.append(DeclareLaunchArgument('use_sim_time', default_value='false'))
    return LaunchDescription([*args, OpaqueFunction(function=resolve_prior)])
