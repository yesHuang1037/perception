"""Drive obstacle expiry with ROS time, without sending a clearing ray or a new cloud."""

import struct
import time
import unittest

from builtin_interfaces.msg import Time
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField


NS = '/ly_sensing_fading_test'
NODE_NAMES = ('fading_on', 'fading_off')
LAYERS = ('occ', 'inf_occ')
STAMP = Time(sec=99)


def generate_test_description():
    nodes = []
    for name in NODE_NAMES:
        params = {
            'use_sim_time': True,
            'input.cloud_topic': f'{NS}/cloud',
            'input.odom_topic': f'{NS}/odometry',
            'input.odom_child_frame': 'sensor',
            'input.lidar_frame': 'sensor',
            'map.size': [6.0, 6.0, 4.0],
            'map.resolution': 0.5,
            'map.inflation.resolution': 0.5,
            'map.esdf.resolution': 0.5,
            'map.filter.point_stride': 1,
            'map.raycasting.range': [0.5, 3.0],
            'map.fading.enabled': name == 'fading_on',
            'map.fading.timeout_sec': 1.0,
            'visualization.rate_hz': 20.0,
        }
        nodes.append(Node(package='ly_sensing', executable='ly_sensing_node', namespace=NS,
                          name=name, parameters=[params], output='screen', remappings=[
                              ('/clock', f'{NS}/clock'), ('/tf', f'{NS}/tf'),
                              ('/tf_static', f'{NS}/tf_static')]))
    return LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()])


class TestFadingPipeline(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.driver = rclpy.create_node('test_driver', namespace=NS)
        self.addCleanup(self.driver.destroy_node)
        self.cloud = self.driver.create_publisher(PointCloud2, 'cloud', qos_profile_sensor_data)
        self.odom = self.driver.create_publisher(Odometry, 'odometry', qos_profile_sensor_data)
        self.clock = self.driver.create_publisher(Clock, 'clock', 10)
        self.received = {}
        for name in NODE_NAMES:
            for layer in LAYERS:
                messages = self.received[name, layer] = []
                self.driver.create_subscription(PointCloud2, f'{name}/map/{layer}', messages.append, 10)
        self.wait_for(
            lambda: all(p.get_subscription_count() == len(NODE_NAMES)
                        for p in (self.cloud, self.odom, self.clock)) and all(
                self.driver.count_publishers(f'{NS}/{name}/map/{layer}') == 1
                for name, layer in self.received), 'DDS discovery')

    def spin(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.driver, timeout_sec=0.02)

    def wait_for(self, predicate, label, timeout=6.0):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(self.driver, timeout_sec=0.02)
        self.assertTrue(predicate(), label)

    def tick(self, ns):
        self.clock.publish(Clock(clock=Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)))
        self.spin(0.1)

    def send_pair(self):
        cloud = PointCloud2()
        cloud.header.frame_id, cloud.header.stamp = 'odom', STAMP
        cloud.width = cloud.height = 1
        cloud.fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                        for i, axis in enumerate('xyz')]
        cloud.point_step = cloud.row_step = 12
        cloud.data = struct.pack('<fff', 1.75, 0.25, 0.25)
        cloud.is_dense = True
        odom = Odometry()
        odom.header.frame_id, odom.header.stamp = 'odom', STAMP
        odom.child_frame_id = 'sensor'
        odom.pose.pose.position.x = 0.25
        odom.pose.pose.position.y = 0.25
        odom.pose.pose.position.z = 0.25
        odom.pose.pose.orientation.w = 1.0
        self.cloud.publish(cloud)
        self.odom.publish(odom)
        self.spin(0.25)

    def test_only_elapsed_node_time_expires_both_layers(self):
        self.tick(100_000_000_000)
        self.send_pair()
        self.tick(100_200_000_000)
        self.wait_for(lambda: all(messages and messages[-1].width > 0
                                  for messages in self.received.values()), 'initial occupancy')

        # Advance wall time, not the node clock; then allow a visualization timer tick.
        before = {key: len(messages) for key, messages in self.received.items()}
        self.spin(1.2)
        self.tick(100_400_000_000)
        self.wait_for(lambda: all(len(messages) > before[key] for key, messages in self.received.items()),
                      'snapshot after the pause')
        self.assertTrue(all(messages[-1].width > 0 for messages in self.received.values()))

        # No more sensor input. A second tick also allows visualization to run after fading.
        self.tick(101_200_000_000)
        self.tick(101_400_000_000)
        self.wait_for(lambda: all(self.received['fading_on', layer][-1].width == 0 for layer in LAYERS),
                      'faded obstacle and its inflation')
        self.assertTrue(all(self.received['fading_off', layer][-1].width > 0 for layer in LAYERS))
        for messages in self.received.values():
            self.assertTrue(all(message.header.stamp == STAMP for message in messages))
