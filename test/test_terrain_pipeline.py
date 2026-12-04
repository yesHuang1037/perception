"""Exercise the terrain output independently of visualization and 3D map commits."""

import math
import struct
import time
import unittest

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster


NS = '/ly_sensing_terrain_test'
ENABLED = ('batch', 'no_lidar_tf')
NODES = (*ENABLED, 'default_off')
TF_REMAPS = [('/tf', f'{NS}/tf'), ('/tf_static', f'{NS}/tf_static')]


def generate_test_description():
    nodes = []
    for name in NODES:
        params = {
            'input.cloud_topic': f'{NS}/cloud',
            'input.odom_topic': f'{NS}/odometry',
            'input.odom_child_frame': 'vehicle',
            'input.lidar_frame': 'missing_lidar',
            'map.integration_frame': 'test_map',
            'map.size': [6.0, 6.0, 4.0],
            'map.resolution': 0.5,
            'map.inflation.resolution': 0.5,
            'map.esdf.resolution': 0.5,
            'map.raycasting.enabled': name == 'no_lidar_tf',
            'map.raycasting.batch_size': 10,
            'map.terrain.size_xy': [1.2, 0.8],
            'map.terrain.resolution_m': 0.2,
            'visualization.enabled': False,
            'visualization.output_frame': 'not_connected',
        }
        if name in ENABLED:
            params.update({'map.terrain.enabled': True, 'map.terrain.tracking_height_m': 0.5})
        nodes.append(Node(package='ly_sensing', executable='ly_sensing_node', namespace=NS,
                          name=name, parameters=[params], remappings=TF_REMAPS, output='screen'))
    return LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()])


class TestTerrainPipeline(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.driver = rclpy.create_node('test_driver', namespace=NS, cli_args=[
            '--ros-args', '-r', f'/tf:={NS}/tf', '-r', f'/tf_static:={NS}/tf_static'])
        self.addCleanup(self.driver.destroy_node)
        self.cloud = self.driver.create_publisher(PointCloud2, 'cloud', qos_profile_sensor_data)
        self.odom = self.driver.create_publisher(Odometry, 'odometry', qos_profile_sensor_data)
        self.static = StaticTransformBroadcaster(self.driver)
        self.received = {name: [] for name in NODES}
        for name in NODES:
            self.driver.create_subscription(PointCloud2, f'{name}/terrain/grid',
                                            self.received[name].append, qos_profile_sensor_data)
        self.wait_for(lambda: self.cloud.get_subscription_count() == len(NODES)
                      and self.odom.get_subscription_count() == len(NODES)
                      and self.driver.count_subscribers(f'{NS}/tf_static') == len(NODES)
                      and all(self.driver.count_publishers(f'{NS}/{name}/terrain/grid') == 1
                              for name in ENABLED), 'DDS discovery')

    def spin(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.driver, timeout_sec=0.02)

    def wait_for(self, predicate, label, timeout=8.0):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(self.driver, timeout_sec=0.02)
        self.assertTrue(predicate(), label)

    def send(self, sec, z, frame='registered_cloud'):
        stamp = Time(sec=sec)
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        msg.height = 1
        msg.is_dense = True
        msg.fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                      for i, axis in enumerate('xyz')]
        positions = [((x + s) * 0.2, (y + s) * 0.2, z)
                     for x in range(-7, 8) for y in range(-7, 8) for s in (0.4, 0.5, 0.6)]
        msg.width = len(positions)
        msg.point_step = 12
        msg.row_step = msg.width * msg.point_step
        msg.data = b''.join(struct.pack('<fff', *point) for point in positions)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'registered_cloud'
        odom.child_frame_id = 'vehicle'
        odom.pose.pose.position.z = 0.5
        odom.pose.pose.orientation.w = 1.0
        self.cloud.publish(msg)
        self.odom.publish(odom)

    def record(self, msg, row, col):
        endian = '>' if msg.is_bigendian else '<'
        return struct.unpack_from(endian + 'fffffBB', msg.data, row * msg.row_step + col * msg.point_step)

    def test_organized_output_before_3d_commit_and_without_ray_tf(self):
        self.assertEqual(self.driver.count_publishers(f'{NS}/default_off/terrain/grid'), 0)
        tf = TransformStamped()
        tf.header.frame_id = 'test_map'
        tf.child_frame_id = 'registered_cloud'
        tf.transform.translation.x = 1.0
        tf.transform.translation.y = -0.4
        tf.transform.translation.z = 0.25
        tf.transform.rotation.w = 1.0
        self.static.sendTransform(tf)
        self.spin(0.2)
        self.send(10, 0.0)
        self.wait_for(lambda: all(self.received[name] for name in ENABLED), 'first grid')
        expected = [('x', 0, PointField.FLOAT32), ('y', 4, PointField.FLOAT32),
                    ('z', 8, PointField.FLOAT32), ('slope_deg', 12, PointField.FLOAT32),
                    ('step_height_m', 16, PointField.FLOAT32), ('ground_valid', 20, PointField.UINT8),
                    ('step_valid', 21, PointField.UINT8)]
        for name in ENABLED:
            msg = self.received[name][-1]
            self.assertEqual(msg.header.frame_id, 'test_map')
            self.assertEqual(msg.header.stamp, Time(sec=10))
            self.assertEqual((msg.width, msg.height), (6, 4))
            self.assertEqual(msg.row_step, msg.width * msg.point_step)
            self.assertEqual(len(msg.data), msg.row_step * msg.height)
            self.assertEqual([(f.name, f.offset, f.datatype) for f in msg.fields], expected)
            self.assertTrue(all(f.count == 1 for f in msg.fields))
            x, y, z, slope, step, ground_valid, step_valid = self.record(msg, 0, 0)
            self.assertAlmostEqual(x, 0.5)
            self.assertAlmostEqual(y, -0.7)
            self.assertAlmostEqual(z, 0.25)
            self.assertAlmostEqual(slope, 0.0)
            self.assertAlmostEqual(step, 0.0)
            self.assertEqual((ground_valid, step_valid), (1, 1))
            self.assertAlmostEqual(self.record(msg, 0, 1)[0] - x, 0.2)
            self.assertAlmostEqual(self.record(msg, 1, 0)[1] - y, 0.2)

        self.send(11, 0.8)
        self.wait_for(lambda: all(len(self.received[name]) == 2 for name in ENABLED), 'unseeded grid')
        for name in ENABLED:
            msg = self.received[name][-1]
            self.assertEqual(msg.header.stamp, Time(sec=11))
            self.assertFalse(msg.is_dense)
            self.assertEqual((msg.width, msg.height), (6, 4))
            for row in range(msg.height):
                for col in range(msg.width):
                    _, _, z, slope, step, ground_valid, step_valid = self.record(msg, row, col)
                    self.assertEqual((ground_valid, step_valid), (0, 0))
                    self.assertTrue(all(math.isnan(v) for v in (z, slope, step)))

        self.send(12, 0.0, frame='no_input_transform')
        self.spin(0.35)
        self.assertTrue(all(len(self.received[name]) == 2 for name in ENABLED))
        self.assertFalse(self.received['default_off'])
