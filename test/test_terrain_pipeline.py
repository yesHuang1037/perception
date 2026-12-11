"""Raw cloud terrain: independent config/map, TF, frame eviction and async lifecycle."""
import json
import math
import struct
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage

NS = '/raw_terrain_test'
NODES = ('baseline', 'no_debug', 'disabled')


def generate_test_description():
    nodes = []
    config = get_package_share_directory('ly_sensing') + '/config/terrain.yaml'
    for name in NODES:
        params = {
            'use_sim_time': True,
            'input.cloud_topic': f'{NS}/cloud', 'input.odom_topic': f'{NS}/odometry',
            'input.odom_child_frame': 'vehicle', 'input.lidar_frame': 'missing_lidar',
            'terrain.enabled': name != 'disabled', 'terrain.integration_frame': 'test_map',
            'terrain.tracking_height_m': 0.5, 'terrain.size_xy': [1.2, 0.8],
            'terrain.resolution_m': 0.1, 'terrain.publish_debug_surfaces': name != 'no_debug',
        }
        # Deliberately incompatible and restrictive map settings cannot affect this node.
        if name == 'no_debug':
            params.update({'map.resolution': 0.07, 'map.filter.point_stride': 10000,
                           'map.filter.intensity_enabled': True, 'map.probability.occupied': 0.99,
                           'map.raycasting.enabled': True, 'map.raycasting.batch_size': 1000,
                           'map.fading.enabled': True, 'map.fading.timeout_sec': 0.001})
        nodes.append(Node(package='ly_sensing', executable='terrain_analysis_node', namespace=NS,
                          name=name, parameters=[config, params], remappings=[
                              ('ly_sensing/terrain/grid', f'{name}/terrain/grid'),
                              ('ly_sensing/terrain/surfaces', f'{name}/terrain/surfaces'),
                              ('/tf', f'{NS}/tf'), ('/tf_static', f'{NS}/tf_static'),
                              ('/clock', f'{NS}/clock')], output='screen',
                          arguments=['--ros-args', '--log-level', f'raw_terrain_test.{name}:=debug']))
    return LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()])


class TestRawTerrainPipeline(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.driver = rclpy.create_node('driver', namespace=NS)
        self.addCleanup(self.driver.destroy_node)
        self.cloud = self.driver.create_publisher(PointCloud2, 'cloud', qos_profile_sensor_data)
        self.odom = self.driver.create_publisher(Odometry, 'odometry', qos_profile_sensor_data)
        self.clock = self.driver.create_publisher(Clock, 'clock', 10)
        self.static = self.driver.create_publisher(TFMessage, 'tf_static', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.received = {name: [] for name in NODES}
        self.surfaces = []
        self.sent_at = {}
        self.receive_ages = []
        for name in NODES:
            def receive(msg, name=name):
                self.received[name].append(msg)
                if name == 'baseline' and msg.header.stamp.sec in self.sent_at:
                    self.receive_ages.append(time.monotonic() - self.sent_at[msg.header.stamp.sec])
            self.driver.create_subscription(PointCloud2, f'{name}/terrain/grid', receive,
                                            qos_profile_sensor_data)
        self.driver.create_subscription(PointCloud2, 'baseline/terrain/surfaces',
                                        self.surfaces.append, qos_profile_sensor_data)
        self.wait_for(lambda: self.cloud.get_subscription_count() == 2
                      and self.odom.get_subscription_count() == 2, 'DDS discovery')
        transform = TransformStamped()
        transform.header.frame_id = 'test_map'
        transform.child_frame_id = 'sensor'
        transform.transform.translation.x = 1.0
        transform.transform.translation.y = -2.0
        transform.transform.translation.z = 0.1
        transform.transform.rotation.z = math.sin(math.pi / 4)
        transform.transform.rotation.w = math.cos(math.pi / 4)
        self.static.publish(TFMessage(transforms=[transform]))
        self.tick(100)
        self.spin(0.3)

    def spin(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.driver, timeout_sec=0.01)

    def wait_for(self, predicate, label, timeout=10.0):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(self.driver, timeout_sec=0.01)
        self.assertTrue(predicate(), label)

    def tick(self, sec):
        self.clock.publish(Clock(clock=Time(sec=sec)))

    def send(self, sec, tracking_x=0.0, frame='test_map', empty=False):
        msg = PointCloud2()
        msg.header.stamp = Time(sec=sec)
        msg.header.frame_id = frame
        msg.height = 1
        msg.is_dense = True
        msg.fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                      for i, axis in enumerate('xyz')]
        positions = [] if empty else [(tracking_x + x * 0.1 + 0.013, y * 0.1 + 0.027, height)
                     for x in range(-10, 11) for y in range(-10, 11) for height in (0.013, 1.013)]
        if frame == 'sensor':
            # Inverse of the published rigid transform; expected map geometry is unchanged.
            positions = [(y + 2.0, 1.0 - x, z - 0.1) for x, y, z in positions]
        msg.width = len(positions)
        msg.point_step = 12
        msg.row_step = msg.width * msg.point_step
        msg.data = b''.join(struct.pack('<fff', *point) for point in positions)
        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = 'test_map'
        odom.child_frame_id = 'vehicle'
        odom.pose.pose.position.x = tracking_x
        odom.pose.pose.position.z = 0.513
        odom.pose.pose.orientation.w = 1.0
        self.sent_at[sec] = time.monotonic()
        self.odom.publish(odom)
        self.cloud.publish(msg)

    @staticmethod
    def record(msg, row, col):
        return struct.unpack_from(('>' if msg.is_bigendian else '<') + 'fffffBB', msg.data,
                                  row * msg.row_step + col * msg.point_step)

    def latest(self, sec):
        self.wait_for(lambda: all(self.received[n] and self.received[n][-1].header.stamp.sec == sec
                                  for n in ('baseline', 'no_debug')), f'output at {sec}')
        self.wait_for(lambda: self.surfaces and self.surfaces[-1].header.stamp.sec == sec,
                      f'surfaces at {sec}')
        return self.received['baseline'][-1]

    def test_raw_geometry_tf_accumulation_and_independence(self):
        self.assertEqual(self.driver.count_publishers(f'{NS}/disabled/terrain/grid'), 0)
        self.assertEqual(self.driver.count_publishers(f'{NS}/no_debug/terrain/surfaces'), 0)
        self.send(10)
        a = self.latest(10)  # First frame publishes: no map and no commit/batch dependency.
        self.assertEqual(a.data, self.received['no_debug'][-1].data)
        self.assertEqual((a.width, a.height, a.point_step), (12, 8, 24))
        self.assertEqual(a.header.frame_id, 'test_map')
        self.assertEqual([(f.name, f.offset) for f in a.fields], [
            ('x', 0), ('y', 4), ('z', 8), ('slope_deg', 12), ('step_height_m', 16),
            ('ground_valid', 20), ('step_valid', 21)])
        for row in range(a.height):
            for col in range(a.width):
                _, _, height, slope, step, ground, step_valid = self.record(a, row, col)
                self.assertEqual((ground, step_valid), (1, 1))
                self.assertAlmostEqual(height, 0.013, places=6)  # Not voxel center 0.025.
                self.assertAlmostEqual(slope, 0.0, places=5)
                self.assertAlmostEqual(step, 0.0, places=5)
        debug = self.surfaces[-1]
        self.assertEqual(debug.width, 2 * a.width * a.height)
        self.assertEqual(debug.point_step, 56)
        self.assertFalse(debug.is_dense)  # Missing free-space evidence is represented by NaN.
        for i in range(debug.width):
            self.assertTrue(math.isnan(struct.unpack_from('<f', debug.data, i * 56 + 36)[0]))
            self.assertNotEqual(debug.data[i * 56 + 52], 2)
        before = len(self.received['baseline'])
        self.send(11, frame='missing_input_tf')
        self.spin(0.3)
        self.assertEqual(len(self.received['baseline']), before)
        self.send(12, frame='sensor')
        transformed = self.latest(12)
        self.assertAlmostEqual(self.record(transformed, 0, 0)[2], 0.013, places=6)
        # Five valid empty frames evict all geometry, including across rejected TF input.
        for sec in range(13, 18):
            self.send(sec, empty=True)
            result = self.latest(sec)
            if sec < 17:
                self.assertTrue(any(self.record(result, y, x)[5]
                                    for y in range(result.height) for x in range(result.width)))
        self.assertEqual(self.surfaces[-1].width, 0)
        self.assertTrue(all(math.isnan(self.record(result, y, x)[2])
                            for y in range(result.height) for x in range(result.width)))
        count = len(self.received['baseline'])
        self.tick(10000)
        self.spin(0.15)
        self.tick(1)
        self.spin(0.15)
        self.assertEqual(len(self.received['baseline']), count, 'clock changes do not generate terrain')
        self.send(18, tracking_x=5.0)
        moved = self.latest(18)
        self.assertGreater(self.record(moved, 0, 0)[0], 4.0)
        start = len(self.received['baseline'])
        for sec in range(20, 40):
            self.send(sec, tracking_x=5.0 + (sec - 20) * 0.01)
            self.spin(0.04)
        during = len(self.received['baseline']) - start
        self.assertGreater(during, 0, 'must publish before continuous input stops')
        self.latest(39)
        # Input timestamp rewind resets accumulated geometry and invalidates in-flight results.
        self.send(2, tracking_x=5.2, empty=True)
        reset = self.latest(2)
        self.assertEqual(self.surfaces[-1].width, 0)
        self.assertTrue(all(math.isnan(self.record(reset, y, x)[2])
                            for y in range(reset.height) for x in range(reset.width)))
        print('RAW_TERRAIN_METRICS ' + json.dumps({
            'continuous_input_frames': 20, 'interval_sec': 0.04,
            'outputs_during_input': during, 'total_outputs': len(self.received['baseline']),
            'max_send_to_receive_sec': max(self.receive_ages)}), flush=True)
