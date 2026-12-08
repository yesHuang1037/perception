"""Exercise independent input frames, a multi-edge TF tree and historical output stamps."""

import math
import struct
import subprocess
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
from nav_msgs.msg import Odometry
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


NS = '/ly_sensing_tf_test'
TF_REMAPS = [('/tf', f'{NS}/tf'), ('/tf_static', f'{NS}/tf_static')]
NODES = ('local', 'global_view', 'ray')
HALF_YAW = math.sqrt(0.5)


def generate_test_description():
    nodes = []
    for name in NODES:
        params = {
            'input.cloud_topic': f'{NS}/cloud',
            'input.odom_topic': f'{NS}/odometry',
            'input.odom_child_frame': 'vehicle',
            'input.lidar_frame': 'scanner',
            'map.size': [10.0, 8.0, 4.0],
            'map.resolution': 0.5,
            'map.inflation.resolution': 0.5,
            'map.esdf.resolution': 0.5,
            'map.filter.point_stride': 1,
            'map.raycasting.enabled': name == 'ray',
            'map.raycasting.range': [0.25, 2.0],
            'visualization.rate_hz': 20.0,
        }
        if name == 'global_view':
            params['visualization.output_frame'] = 'map'
        elif name == 'ray':
            params['visualization.output_frame'] = 'survey'
        nodes.append(Node(package='ly_sensing', executable='ly_sensing_node', namespace=NS,
                          name=name, parameters=[params], remappings=TF_REMAPS, output='screen'))
    return LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()])


def transform(parent, child, xyz, stamp=0, yaw90=False, nanosec=0):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = parent, child
    msg.header.stamp = Time(sec=stamp, nanosec=nanosec)
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = xyz
    msg.transform.rotation.w = HALF_YAW if yaw90 else 1.0
    msg.transform.rotation.z = HALF_YAW if yaw90 else 0.0
    return msg


def points(msg):
    fmt = '>fff' if msg.is_bigendian else '<fff'
    offsets = {field.name: field.offset for field in msg.fields}
    assert [offsets[f] for f in 'xyz'] == [0, 4, 8]
    return [struct.unpack_from(fmt, msg.data, y * msg.row_step + x * msg.point_step)
            for y in range(msg.height) for x in range(msg.width)]


class TestTfPipeline(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.driver = rclpy.create_node('test_driver', namespace=NS, cli_args=[
            '--ros-args', '-r', f'/tf:={NS}/tf', '-r', f'/tf_static:={NS}/tf_static'])
        self.addCleanup(self.driver.destroy_node)
        self.cloud = self.driver.create_publisher(PointCloud2, 'cloud', qos_profile_sensor_data)
        self.odom = self.driver.create_publisher(Odometry, 'odometry', qos_profile_sensor_data)
        self.tf = TransformBroadcaster(self.driver)
        self.static = StaticTransformBroadcaster(self.driver)
        self.received = {name: [] for name in NODES}
        self.markers = {name: [] for name in ('local', 'global_view')}
        for name in NODES:
            self.driver.create_subscription(PointCloud2, f'{name}/map/occ', self.received[name].append, 10)
        for name in self.markers:
            self.driver.create_subscription(MarkerArray, f'{name}/map/map_bound', self.markers[name].append, 10)
        self.wait_for(lambda: self.cloud.get_subscription_count() == len(NODES)
                      and self.odom.get_subscription_count() == len(NODES)
                      and self.driver.count_subscribers(f'{NS}/tf') == len(NODES)
                      and self.driver.count_subscribers(f'{NS}/tf_static') == len(NODES)
                      and all(self.driver.count_publishers(f'{NS}/{name}/map/occ') == 1 for name in NODES),
                      'DDS discovery')

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.driver, timeout_sec=0.02)

    def wait_for(self, condition, label, timeout=6.0):
        end = time.monotonic() + timeout
        while not condition() and time.monotonic() < end:
            rclpy.spin_once(self.driver, timeout_sec=0.02)
        self.assertTrue(condition(), label)

    def input_tf(self, stamp, include_cloud=True):
        # Each edge has a sample only at its input message's timestamp, not both.
        transforms = [transform('odom', 'odometry_reference', (1.0, 0.0, 0.0), stamp,
                                nanosec=20_000_000)]
        if include_cloud:
            transforms.append(transform('odom', 'registered_cloud', (4.0, 0.0, 0.0), stamp, yaw90=True))
        self.tf.sendTransform(transforms)
        self.spin(0.1)

    def send_pair(self, stamp, child='vehicle', point=(1.25, 0.75, 0.25)):
        cloud = PointCloud2()
        cloud.header.frame_id = 'registered_cloud'
        cloud.header.stamp = Time(sec=stamp)
        cloud.width = cloud.height = 1
        cloud.fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                        for i, axis in enumerate('xyz')]
        cloud.is_dense = True
        cloud.point_step = cloud.row_step = 12
        cloud.data = struct.pack('<fff', *point)
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = 'odometry_reference', child
        odom.header.stamp = Time(sec=stamp, nanosec=20_000_000)
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        p.x, p.y, p.z = -0.75, 0.25, 0.25
        q.w = q.z = HALF_YAW
        self.cloud.publish(cloud)
        self.odom.publish(odom)
        self.spin(0.1)
        # Give ApproximateTime a later sample to finalize its non-zero-delta candidate.
        cloud.header.stamp.nanosec = 100_000_000
        self.cloud.publish(cloud)

    def message_at(self, name, stamp):
        return next((msg for msg in reversed(self.received[name]) if msg.header.stamp.sec == stamp), None)

    def marker_at(self, name, stamp):
        msg = self.marker_array_at(name, stamp)
        return next((m for m in msg.markers if m.ns == 'ly_sensing_bounds' and m.id == 1),
                    None) if msg is not None else None

    def marker_array_at(self, name, stamp):
        return next((msg for msg in reversed(self.markers[name])
                     if msg.markers and msg.markers[0].header.stamp.sec == stamp), None)

    def assert_labels(self, stamp, output_offset):
        self.wait_for(lambda: all(self.marker_array_at(n, stamp) is not None for n in self.markers),
                      f'bound labels at {stamp}')
        local = self.marker_array_at('local', stamp)
        output = self.marker_array_at('global_view', stamp)
        expected = {0: ('Visualization region', True, False),
                    1: ('Local map window', False, False),
                    2: ('Update candidate bounds', False, True)}
        for msg, frame in ((local, 'odom'), (output, 'map')):
            self.assertEqual(len(msg.markers), 6, 'ESDF disabled: three boxes and three labels')
            self.assertEqual(len({(m.ns, m.id) for m in msg.markers}), 6)
            labels = {m.id: m for m in msg.markers if m.ns == 'ly_sensing_bounds_labels'}
            self.assertEqual(set(labels), set(expected))
            for marker_id, (text, _, _) in expected.items():
                label = labels[marker_id]
                self.assertEqual(label.type, Marker.TEXT_VIEW_FACING)
                self.assertEqual(label.action, Marker.ADD)
                self.assertEqual(label.text, text)
                self.assertEqual(label.header.frame_id, frame)
                self.assertEqual(label.header.stamp, Time(sec=stamp))
                self.assertEqual((label.color.r, label.color.g, label.color.b, label.color.a),
                                 (1.0, 1.0, 1.0, 1.0))
                self.assertAlmostEqual(label.scale.z, 0.22)
                self.assertEqual(label.pose.orientation.w, 1.0)
        local_by_key = {(m.ns, m.id): m for m in local.markers}
        output_labels = {m.id: m for m in output.markers if m.ns == 'ly_sensing_bounds_labels'}
        for marker_id, (_, max_x, max_y) in expected.items():
            box = local_by_key[('ly_sensing_bounds', marker_id)]
            anchor = local_by_key[('ly_sensing_bounds_labels', marker_id)].pose.position
            self.assertAlmostEqual(anchor.x, (max if max_x else min)(p.x for p in box.points))
            self.assertAlmostEqual(anchor.y, (max if max_y else min)(p.y for p in box.points))
            self.assertAlmostEqual(anchor.z, max(p.z for p in box.points) + 0.2)
            transformed = output_labels[marker_id].pose.position
            self.assertAlmostEqual(transformed.x, output_offset[0] - anchor.y)
            self.assertAlmostEqual(transformed.y, output_offset[1] + anchor.x)
            self.assertAlmostEqual(transformed.z, output_offset[2] + anchor.z)

    def assert_cloud(self, name, stamp, frame, expected):
        self.wait_for(lambda: self.message_at(name, stamp) is not None, f'{name} cloud at {stamp}')
        msg = self.message_at(name, stamp)
        self.assertEqual(msg.header.frame_id, frame)
        self.assertEqual(msg.header.stamp, Time(sec=stamp))
        self.assertCountEqual(points(msg), expected)

    def test_local_storage_and_historical_output(self):
        self.input_tf(99, include_cloud=False)
        self.send_pair(99)
        self.spin(0.3)
        self.assertFalse(self.received['local'], 'missing input TF must not commit')

        self.input_tf(100)
        self.send_pair(100, child='wrong_child')
        self.spin(0.3)
        self.assertFalse(self.received['local'], 'unexpected odometry child must not commit')

        self.send_pair(100)
        first = (3.25, 1.25, 0.25)
        self.assert_cloud('local', 100, 'odom', [first])
        self.assertFalse(self.received['ray'], 'missing extrinsic must block rays')
        self.assertFalse(self.received['global_view'], 'missing output TF must block only that output')

        self.static.sendTransform([transform('map', 'alignment', (10.0, 20.0, 1.0), yaw90=True),
                                   transform('vehicle', 'mount', (1.5, -1.0, 0.0)),
                                   transform('mount', 'scanner', (0.0, -0.5, 0.0)),
                                   transform('odom', 'survey', (0.0, 0.0, -2.0))])
        self.tf.sendTransform(transform('alignment', 'odom', (2.0, 1.0, 0.0), 100))
        # No new pair: the pending output retries the same committed snapshot and timestamp.
        self.assert_cloud('global_view', 100, 'map', [(7.75, 25.25, 1.25)])
        self.wait_for(lambda: all(self.marker_at(n, 100) is not None for n in self.markers), 'map bounds')
        local = self.marker_at('local', 100)
        output = self.marker_at('global_view', 100)
        self.assertEqual(output.header.frame_id, 'map')
        self.assertEqual(output.header.stamp, local.header.stamp)
        self.assertEqual(len(output.points), 24)
        for p, q in zip(local.points, output.points):
            self.assertAlmostEqual(q.x, 9.0 - p.y)
            self.assertAlmostEqual(q.y, 22.0 + p.x)
            self.assertAlmostEqual(q.z, 1.0 + p.z)
        self.assert_labels(100, (9.0, 22.0, 1.0))

        self.tf.sendTransform(transform('alignment', 'odom', (-1.0, 3.0, 0.0), 101))
        count = len(self.received['global_view'])
        self.wait_for(lambda: len(self.received['global_view']) > count + 2, 'repeat historical output')
        for msg in self.received['global_view'][count:]:
            self.assertEqual(msg.header.stamp, Time(sec=100))
            self.assertEqual(points(msg), [(7.75, 25.25, 1.25)])
        self.assert_labels(100, (9.0, 22.0, 1.0))

        # The next point is new; the first point must survive in odom and be re-expressed with it.
        self.input_tf(101)
        self.send_pair(101, point=(1.75, 0.75, 0.25))
        second = (3.25, 1.75, 0.25)
        self.assert_cloud('local', 101, 'odom', [first, second])
        self.assert_cloud('global_view', 101, 'map', [(5.75, 22.25, 1.25), (5.25, 22.25, 1.25)])
        self.assert_labels(101, (7.0, 19.0, 1.0))
        # Only the actual lidar origin makes the new point fall within the 2 m ray range.
        self.assert_cloud('ray', 101, 'survey', [(3.25, 1.75, 2.25)])


class TestParameterMigration(unittest.TestCase):
    def test_legacy_yaml_is_rejected(self):
        executable = Path(get_package_prefix('ly_sensing')) / 'lib/ly_sensing/ly_sensing_node'
        with tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp) / 'old_input.yaml'
            config.write_text('/**:\n  ros__parameters:\n    input:\n      map_frame: old_map\n')
            result = subprocess.run([str(executable), '--ros-args', '--params-file', str(config)],
                                    capture_output=True, text=True, timeout=6)
        self.assertEqual(result.returncode, 1, result.stderr)
        for text in ('input.map_frame was removed', 'map.integration_frame', 'visualization.output_frame'):
            self.assertIn(text, result.stderr)
