"""Invalid file configuration reports startup ERROR and exits without business publishers."""
import atexit
from pathlib import Path
import tempfile
import unittest

import yaml
import copy

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers


@launch_testing.markers.keep_alive
def generate_test_description():
    config = Path(get_package_share_directory('ly_sensing')) / 'config'
    directory = tempfile.TemporaryDirectory(prefix='dynamic-invalid-')
    atexit.register(directory.cleanup)
    base = Path(directory.name)
    common = [str(config / name) for name in ('input.yaml', 'mapping.yaml', 'visualization.yaml')]
    common.append({'map.terrain.enabled': False})
    source = yaml.safe_load((config / 'dynamic_obstacles.yaml').read_text())
    text = copy.deepcopy(source)
    text['/**']['ros__parameters']['dynamic'].update(
        prior_pcd='', z_min_offset_m=float('nan'), z_max_offset_m=float('nan'))
    configured = copy.deepcopy(text)
    configured['/**']['ros__parameters']['dynamic'].update(z_min_offset_m=-0.2, z_max_offset_m=0.3)
    bad_pcd = copy.deepcopy(configured)
    bad_pcd['/**']['ros__parameters']['dynamic']['prior_pcd'] = str(base / 'missing.pcd')
    no_difference = copy.deepcopy(configured)
    no_difference['/**']['ros__parameters']['dynamic']['difference_enabled'] = False
    cases = [
        ('heights', text, {}, 'dynamic.z_min_offset_m/z_max_offset_m'),
        ('prior', configured, {}, 'dynamic.prior_pcd'),
        ('bad_pcd', bad_pcd, {}, 'cannot load prior PCD'),
        ('dimensions', configured, {'dynamic.size_x_m': 6.0}, 'dynamic.size_x_m/size_y_m removed'),
        ('range', configured, {'visualization.range': [4.01, 5.0, 4.0]}, 'integer cell counts'),
    ]
    for name, extra, message in (
        ('density_zero', {'dynamic.density_radius_m': 0.0}, 'dynamic.density_radius_m'),
        ('density_nan', {'dynamic.density_radius_m': float('nan')}, 'dynamic.density_radius_m'),
        ('density_count', {'dynamic.density_min_points': 0}, 'dynamic.density_min_points'),
        ('density_count_negative', {'dynamic.density_min_points': -1}, 'dynamic.density_min_points'),
        ('density_count_type', {'dynamic.density_min_points': 2.5}, 'dynamic.density_min_points'),
        ('area_negative', {'dynamic.min_projected_area_m2': -0.01}, 'dynamic.min_projected_area_m2'),
        ('area_inf', {'dynamic.min_projected_area_m2': float('inf')}, 'dynamic.min_projected_area_m2'),
        ('empty_topic', {'visualization.topics.dynamic_grid': ''}, 'topic must not be empty'),
        ('bad_topic', {'visualization.topics.dynamic_grid': '/bad topic'}, 'topic name'),
        ('duplicate_topic', {'dynamic.publish_debug_topics': True,
                             'visualization.topics.dynamic_grid': '~/same',
                             'visualization.topics.dynamic_status': '~/same'}, 'duplicate enabled output topic'),
    ):
        cases.append((name, no_difference, extra, message))
    cases.append(('remapped_collision', no_difference, {'dynamic.publish_debug_topics': True},
                  'duplicate enabled output topic'))
    nodes = []
    for name, content, extra, _ in cases:
        path = base / f'{name}.yaml'
        path.write_text(yaml.safe_dump(content))
        nodes.append(Node(package='ly_sensing', executable='dynamic_obstacles_node',
                          namespace='/dynamic_config_test', name=name,
                          parameters=[*common, str(path), extra], output='screen',
                          remappings=[('~/dynamic/grid', '~/collision'),
                                      ('~/dynamic/status', '~/collision')]
                          if name == 'remapped_collision' else []))
    return LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        'cases': [(n, case[3]) for n, case in zip(nodes, cases)]}


class TestInvalidConfig(unittest.TestCase):
    def test_errors_exit(self, proc_info, proc_output, cases):
        for node, message in cases:
            proc_info.assertWaitForShutdown(process=node, timeout=15)
            launch_testing.asserts.assertExitCodes(proc_info, process=node, allowable_exit_codes=[1])
            proc_output.assertWaitFor('[ERROR]', process=node, timeout=5)
            proc_output.assertWaitFor('[Dynamic/Startup] validation failed:', process=node)
            proc_output.assertWaitFor(message, process=node)
