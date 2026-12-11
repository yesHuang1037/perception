"""统一感知入口：配置开关选择建图／动态节点，以及独立的地形节点。"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch_ros.utilities import to_parameters_list


def read_parameters(context, config_names, node_name):
    """按节点名和 launch 命名空间读取配置，采用 ROS launch 的参数展开规则。"""
    paths = [Path(LaunchConfiguration(name).perform(context)) for name in config_names]
    namespace = context.launch_configurations.get('ros_namespace', '/')
    return {p.name: p.value for p in to_parameters_list(context, node_name, namespace, paths)}


def bool_parameter(parameters, name, default):
    value = parameters.get(name, default)
    if type(value) is not bool:
        raise RuntimeError(f'{name}: expected a boolean true or false, got {value!r}')
    return value


def launch_nodes(context):
    configs = ('input_config', 'mapping_config', 'visualization_config', 'dynamic_config')
    parameters = read_parameters(context, configs, 'ly_sensing')
    dynamic_enabled = bool_parameter(parameters, 'dynamic.enabled', False)
    terrain_parameters = read_parameters(context, ('input_config', 'terrain_config'),
                                         'terrain_analysis')
    terrain_enabled = bool_parameter(terrain_parameters, 'terrain.enabled', False)
    overrides = {}
    if dynamic_enabled and bool_parameter(parameters, 'dynamic.difference_enabled', True):
        prior = parameters.get('dynamic.prior_pcd', '')
        if isinstance(prior, str) and prior.startswith('package://'):
            package, separator, relative = prior[len('package://'):].partition('/')
            if not package or not separator or not relative:
                raise RuntimeError('dynamic.prior_pcd: expected package://package/relative/path')
            overrides['dynamic.prior_pcd'] = str(
                Path(get_package_share_directory(package)) / relative)

    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    # 动态节点自身包含 ROG-Map；两个入口互斥，避免重复建图及同名发布器。
    executable = 'dynamic_obstacles_node' if dynamic_enabled else 'ly_sensing_node'
    map_configs = configs if dynamic_enabled else configs[:-1]
    nodes = [Node(package='ly_sensing', executable=executable, name='ly_sensing',
                  output='screen', parameters=[LaunchConfiguration(k) for k in map_configs]
                  + [overrides, clock])]
    if terrain_enabled:
        nodes.append(Node(package='ly_sensing', executable='terrain_analysis_node',
                          name='terrain_analysis', output='screen', parameters=[
                              LaunchConfiguration('input_config'),
                              LaunchConfiguration('terrain_config'), clock]))
    return [LogInfo(msg=f'Perception: {executable}; terrain.enabled={terrain_enabled}'), *nodes]


def generate_launch_description():
    configs = {
        'input_config': 'input.yaml',
        'mapping_config': 'mapping.yaml',
        'visualization_config': 'visualization.yaml',
        'dynamic_config': 'dynamic_obstacles.yaml',
        'terrain_config': 'terrain.yaml',
    }
    arguments = [DeclareLaunchArgument(
        name, default_value=PathJoinSubstitution([FindPackageShare('ly_sensing'), 'config', file]),
        description=f'Path to the ROS 2 parameter file replacing {file}',
    ) for name, file in configs.items()]
    arguments.append(DeclareLaunchArgument('use_sim_time', default_value='false'))
    return LaunchDescription([*arguments, OpaqueFunction(function=launch_nodes)])
