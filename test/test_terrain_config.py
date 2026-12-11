"""Independent terrain validation and explicit legacy configuration rejection."""
import unittest
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers


@launch_testing.markers.keep_alive
def generate_test_description():
    cases = [
        ('zero_age', 'terrain.max_result_age_sec', 0.0),
        ('negative_age', 'terrain.max_result_age_sec', -0.5),
        ('nan_age', 'terrain.max_result_age_sec', float('nan')),
        ('inf_age', 'terrain.max_result_age_sec', float('inf')),
        ('zero_frames', 'terrain.accumulation_frames', 0),
        ('fractional_frames', 'terrain.accumulation_frames', 1.5),
        ('zero_limit', 'terrain.max_accumulated_points', 0),
        ('bad_support', 'terrain.support_resolution_m', 0.03),
        ('old_free', 'terrain.below_free_ratio', 0.75),
        ('old_namespace', 'map.terrain.enabled', True),
    ]
    nodes = [Node(package='ly_sensing', executable='terrain_analysis_node',
                  namespace='/terrain_config_test', name=name,
                  parameters=[{'terrain.enabled': False, key: value}], output='screen')
             for name, key, value in cases]
    nodes.append(Node(package='ly_sensing', executable='ly_sensing_node',
                      name='old_map_config', parameters=[{'map.terrain.enabled': False}],
                      output='screen'))
    keys = [key for _, key, _ in cases] + ['map.terrain.enabled']
    return LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {'nodes': nodes, 'keys': keys}


class TestTerrainConfig(unittest.TestCase):
    def test_invalid_config_exits_with_parameter_name(self, proc_info, proc_output, nodes, keys):
        for node, key in zip(nodes, keys):
            proc_info.assertWaitForShutdown(process=node, timeout=15)
            launch_testing.asserts.assertExitCodes(proc_info, process=node, allowable_exit_codes=[1])
            proc_output.assertWaitFor(key, process=node, timeout=5)
