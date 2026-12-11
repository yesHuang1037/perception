"""Installed YAML inheritance, file-only height setup and grid/debug output equivalence."""
import atexit
import json
import os
from pathlib import Path
import struct
import tempfile
import time
import unittest

import yaml
from rcl_interfaces.srv import GetParameters

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
from nav_msgs.msg import Odometry, OccupancyGrid
import rclpy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String

NS = '/dynamic_defaults_test'
PRIOR = [(0.625 + .05 * i, .625, .125) for i in range(3)]
ADDED = [(1.125 + .05 * i, 1.125 + .05 * j, .125) for i in range(3) for j in range(3)]
NOISE = [(-1.125 + .05 * i, -1.125, .125) for i in range(3)]
SMALL = [(1.125, -1.125, .025 + .05 * i) for i in range(6)]


def generate_test_description():
    directory = tempfile.TemporaryDirectory(prefix='dynamic-defaults-')
    atexit.register(directory.cleanup)
    base = Path(directory.name)
    prior = base / 'prior.pcd'
    prior.write_text('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                     'WIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA ascii\n' +
                     ''.join(' '.join(map(str, p)) + '\n' for p in PRIOR))
    config = Path(get_package_share_directory('ly_sensing')) / 'config'
    # Configure required values in an actual YAML, without numeric/path launch overrides.
    dynamic_config = yaml.safe_load((config / 'dynamic_obstacles.yaml').read_text())
    dynamic = dynamic_config['/**']['ros__parameters']['dynamic']
    # Freeze the filter acceptance fixture even when the operational YAML disables filters.
    # Keep the installed operational file, including the user's Z offsets, untouched.
    dynamic.update(difference_enabled=True, prior_pcd=str(prior), z_min_offset_m=-0.25, z_max_offset_m=0.25,
                   density_filter_enabled=True, area_filter_enabled=True)
    nodes = []
    for name in ('default', 'debug', 'renamed'):
        path = base / f'{name}.yaml'
        dynamic['publish_debug_topics'] = name != 'default'
        path.write_text(yaml.safe_dump(dynamic_config))
        # Non-square range and deliberately irrelevant Z detect both dimension mistakes.
        vis = base / f'{name}-vis.yaml'
        visualization = yaml.safe_load((config / 'visualization.yaml').read_text())
        visualization['/**']['ros__parameters']['visualization']['range'] = [4.0, 5.0, 0.01]
        if name == 'renamed':
            visualization['/**']['ros__parameters']['visualization']['topics'].update(
                dynamic_grid='local_grid', dynamic_structured_cloud='~/stable',
                dynamic_obstacle_cloud=f'{NS}/obstacles', dynamic_status=f'{NS}/health')
        vis.write_text(yaml.safe_dump(visualization))
        params = [str(config / 'input.yaml'), str(config / 'mapping.yaml'), str(vis), str(path),
                  {'input.cloud_topic': f'{NS}/cloud', 'input.odom_topic': f'{NS}/odom',
                   'dynamic.state_topic': f'{NS}/state'}]
        nodes.append(Node(package='ly_sensing', executable='dynamic_obstacles_node', namespace=NS,
                          name=name, parameters=params, output='screen'))
    return LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {
        'default_node': nodes[0], 'debug_node': nodes[1]}


class TestDefaults(unittest.TestCase):
    def test_yaml_and_publication_switch(self, proc_output, default_node, debug_node):
        for node in (default_node, debug_node):
            proc_output.assertWaitFor('XY=4.000x5.000 m from visualization.range', process=node)
            proc_output.assertWaitFor('grid=80x100', process=node)
        proc_output.assertWaitFor('debug_topics=false', process=default_node)
        proc_output.assertWaitFor('debug_topics=true', process=debug_node)
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        driver = rclpy.create_node('driver', namespace=NS)
        self.addCleanup(driver.destroy_node)
        cloud_pub = driver.create_publisher(PointCloud2, 'cloud', 10)
        odom_pub = driver.create_publisher(Odometry, 'odom', 10)
        state_pub = driver.create_publisher(String, 'state', 10)
        grids = {name: [] for name in ('default', 'debug', 'renamed')}
        for name in grids:
            topic = 'local_grid' if name == 'renamed' else f'{name}/dynamic/grid'
            driver.create_subscription(OccupancyGrid, topic, grids[name].append, 10)
        obstacles, statuses = [], []
        driver.create_subscription(PointCloud2, 'debug/dynamic/obstacle_cloud', obstacles.append, 10)
        driver.create_subscription(String, 'debug/dynamic/status', statuses.append, 10)

        renamed = {key: [] for key in ('structured', 'obstacles', 'status')}
        driver.create_subscription(PointCloud2, 'renamed/stable', renamed['structured'].append, 10)
        driver.create_subscription(PointCloud2, 'obstacles', renamed['obstacles'].append, 10)
        driver.create_subscription(String, 'health', renamed['status'].append, 10)

        def spin(duration=.1):
            end = time.monotonic() + duration
            while time.monotonic() < end:
                rclpy.spin_once(driver, timeout_sec=.01)

        def wait(predicate):
            end = time.monotonic() + 8.0
            while not predicate() and time.monotonic() < end:
                rclpy.spin_once(driver, timeout_sec=.01)
            self.assertTrue(predicate())

        wait(lambda: all(p.get_subscription_count() == 3 for p in (cloud_pub, odom_pub, state_pub)))
        for name in grids:
            client = driver.create_client(GetParameters, f'{name}/get_parameters')
            self.assertTrue(client.wait_for_service(timeout_sec=5))
            request = GetParameters.Request(names=['map.filter.point_stride', 'map.raycasting.batch_size',
                'map.fading.timeout_sec', 'dynamic.density_filter_enabled', 'dynamic.density_radius_m',
                'dynamic.density_min_points', 'dynamic.area_filter_enabled',
                'dynamic.min_projected_area_m2'])
            future = client.call_async(request)
            wait(future.done)
            values = future.result().values
            self.assertEqual([values[0].integer_value, values[1].integer_value], [2, 1])
            self.assertEqual(values[2].double_value, 5.0)
            self.assertTrue(values[3].bool_value)
            self.assertEqual(values[4].double_value, .15)
            self.assertEqual(values[5].integer_value, 6)
            self.assertTrue(values[6].bool_value)
            self.assertEqual(values[7].double_value, .02)
        for name in grids:
            for topic in ('grid', 'structured_cloud', 'obstacle_cloud', 'status'):
                self.assertEqual(driver.count_publishers(f'{NS}/{name}/dynamic/{topic}'),
                                 int(name != 'renamed' and (name == 'debug' or topic == 'grid')))
        self.assertGreater(driver.count_publishers('/rosout'), 0)
        state_pub.publish(String(data=json.dumps(dict(trusted=True, has_map=True, stamp_ns=100_000_000_000,
            runtime_generation=1, epoch=1, state_generation=1, pose_revision=1))))
        wait(lambda: statuses and json.loads(statuses[-1].data)['reason'] == 'waiting_for_fresh_pair')
        spin()
        # Preserve stride=2; noise survives structure filtering, SMALL survives density only.
        points = [p for p in PRIOR + ADDED + NOISE + SMALL for _ in range(2)]
        cloud = PointCloud2()
        cloud.header.frame_id, cloud.header.stamp = 'map', Time(sec=100)
        cloud.width, cloud.height = len(points), 1
        cloud.fields = [PointField(name=a, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                        for i, a in enumerate('xyz')]
        cloud.point_step, cloud.row_step = 12, 12 * len(points)
        cloud.data = b''.join(struct.pack('<fff', *point) for point in points)
        cloud.is_dense = True
        odom = Odometry()
        odom.header = cloud.header
        odom.child_frame_id = 'imu'
        odom.pose.pose.position.x = odom.pose.pose.position.y = odom.pose.pose.position.z = .125
        odom.pose.pose.orientation.w = 1.0
        cloud_pub.publish(cloud)
        odom_pub.publish(odom)
        wait(lambda: all(grids.values()) and obstacles and all(renamed.values()))
        for results in grids.values():
            self.assertEqual((results[-1].info.width, results[-1].info.height), (80, 100))
            self.assertAlmostEqual(results[-1].info.resolution, .05)
            self.assertIn(100, results[-1].data)
            self.assertIn(0, results[-1].data)
            self.assertEqual(results[-1].header.stamp, Time(sec=100))
            self.assertEqual(sum(v == 100 for v in results[-1].data), len(ADDED))
        self.assertEqual(grids['default'][-1], grids['debug'][-1])
        self.assertEqual(grids['default'][-1], grids['renamed'][-1])
        self.assertEqual(renamed['obstacles'][-1], obstacles[-1])
        self.assertEqual(renamed['structured'][-1].width, len(PRIOR + ADDED + NOISE + SMALL))
        self.assertEqual(obstacles[-1].width, len(ADDED + SMALL))
        # Debug off must retain the gate and stop producing grids on untrusted state.
        counts = {name: len(values) for name, values in grids.items()}
        state_pub.publish(String(data=json.dumps(dict(trusted=False, has_map=True, stamp_ns=100_100_000_000,
            runtime_generation=1, epoch=1, state_generation=1, pose_revision=1))))
        spin()
        cloud.header.stamp = odom.header.stamp = Time(sec=100, nanosec=100_000_000)
        cloud_pub.publish(cloud)
        odom_pub.publish(odom)
        spin(.2)
        self.assertEqual({name: len(values) for name, values in grids.items()}, counts)

        output = ''.join(event.text.decode('utf-8', errors='replace') for event in proc_output)
        for forbidden in ('[Dynamic/Map]', '[ProbMap]', '[InfMap]', '[CounterMap]', '[ESDFMap]',
                          'local_map_size_', 'Clear all local map', 'point_stride='):
            self.assertNotIn(forbidden, output)
        self.assertIn('\033[1;36m-- [Dynamic/Prior] --\033[0m', output)
