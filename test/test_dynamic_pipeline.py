"""Synthetic contracts for dynamic gating, generation cancellation and output freshness."""
import atexit
import json
import os
import re
import struct
import tempfile
import time
import unittest
from types import SimpleNamespace

from builtin_interfaces.msg import Time
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rcl_interfaces.msg import Log
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String

NS = '/dynamic_obstacles_test'
STATIC = [(0.625, 0.625, 0.125), (0.875, 0.625, 0.125), (1.125, 0.625, 0.125)]
ADDED = [(1.125, 1.125, 0.125), (1.375, 1.125, 0.125), (1.625, 1.125, 0.125)]


def create_test_description(difference_enabled=True):
    handle = tempfile.NamedTemporaryFile(mode='w', suffix='.pcd', delete=False)
    with handle:
        handle.write('VERSION .7\nFIELDS x y z\nSIZE 8 8 8\nTYPE F F F\nCOUNT 1 1 1\n'
                     'WIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA ascii\n')
        for p in STATIC:
            handle.write(' '.join(map(str, p)) + '\n')
    atexit.register(lambda: os.unlink(handle.name) if os.path.exists(handle.name) else None)
    params = {
        'input.cloud_topic': f'{NS}/cloud', 'input.odom_topic': f'{NS}/odom',
        'input.odom_child_frame': 'imu', 'input.lidar_frame': 'imu',
        'map.integration_frame': 'map', 'map.size': [6.0, 6.0, 4.0],
        'map.resolution': 0.25, 'map.inflation.resolution': 0.25,
        'map.esdf.resolution': 0.25, 'map.esdf.enabled': False,
        'map.filter.point_stride': 1, 'map.raycasting.batch_size': 1,
        'map.raycasting.enabled': False,
        'map.fading.enabled': True, 'map.fading.timeout_sec': 0.5,
        'dynamic.state_topic': f'{NS}/state', 'dynamic.prior_pcd': handle.name,
        'dynamic.z_min_offset_m': -0.5, 'dynamic.z_max_offset_m': 0.5,
        'dynamic.grid_resolution_m': 0.25, 'dynamic.closing_enabled': False,
        'dynamic.density_filter_enabled': False, 'dynamic.area_filter_enabled': False,
        'visualization.enabled': False, 'visualization.range': [6.0, 6.0, 4.0],
        'dynamic.publish_debug_topics': True,
        'dynamic.difference_enabled': difference_enabled,
    }
    if not difference_enabled:
        # Exercise the actual launch path: disabled difference must not resolve this package.
        import yaml
        from pathlib import Path
        from ament_index_python.packages import get_package_share_directory
        from launch.actions import GroupAction, IncludeLaunchDescription
        from launch.launch_description_sources import PythonLaunchDescriptionSource
        from launch_ros.actions import PushRosNamespace
        params['dynamic.enabled'] = True
        params['dynamic.prior_pcd'] = 'package://deliberately_missing_prior_package/map.pcd'
        for key, topic in (('grid', 'grid'), ('structured_cloud', 'structured_cloud'),
                           ('obstacle_cloud', 'obstacle_cloud'), ('status', 'status')):
            params[f'visualization.topics.dynamic_{key}'] = f'{NS}/custom/{topic}'
        file = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False)
        with file:
            nested = {}
            for key, value in params.items():
                fields = key.split('.')
                node = nested
                for field in fields[:-1]:
                    node = node.setdefault(field, {})
                node[fields[-1]] = value
            yaml.safe_dump({'/**': {'ros__parameters': nested}}, file)
        atexit.register(lambda: os.unlink(file.name) if os.path.exists(file.name) else None)
        launch_path = Path(get_package_share_directory('ly_sensing')) / 'launch/dynamic_obstacles.launch.py'
        entry = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_path)),
                                        launch_arguments={'dynamic_config': file.name}.items())
        return LaunchDescription([GroupAction([PushRosNamespace(NS), entry]),
                                  launch_testing.actions.ReadyToTest()])
    node = Node(package='ly_sensing', executable='dynamic_obstacles_node', namespace=NS,
                name='detector', parameters=[params], output='screen')
    return LaunchDescription([node, launch_testing.actions.ReadyToTest()])


def generate_test_description():
    return create_test_description()


def stamp(ns):
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def stamp_ns(value):
    return value.sec * 1_000_000_000 + value.nanosec


class TestDynamicPipeline(unittest.TestCase):
    difference_enabled = True

    def output_topic(self, name):
        prefix = 'detector/dynamic' if self.difference_enabled else 'custom'
        return f'{NS}/{prefix}/{name}'

    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.driver = rclpy.create_node('driver', namespace=NS)
        self.addCleanup(self.driver.destroy_node)
        self.cloud = self.driver.create_publisher(PointCloud2, 'cloud', 10)
        self.odom = self.driver.create_publisher(Odometry, 'odom', 10)
        self.state = self.driver.create_publisher(String, 'state', 10)
        self.grids, self.structured, self.obstacles, self.status = [], [], [], []
        for kind, topic, dest in [(OccupancyGrid, 'grid', self.grids),
                                 (PointCloud2, 'structured_cloud', self.structured),
                                 (PointCloud2, 'obstacle_cloud', self.obstacles),
                                 (String, 'status', self.status)]:
            self.driver.create_subscription(kind, self.output_topic(topic), dest.append, 10)
        self.t = 100_000_000_000
        self.version = 1
        self.state_fields = {}
        self.wait(lambda: all(p.get_subscription_count() == 1 for p in
                             (self.cloud, self.odom, self.state)), 'discovery')

    def spin(self, duration=0.1):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.driver, timeout_sec=0.01)

    def wait(self, predicate, label, timeout=6.0):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(self.driver, timeout_sec=0.01)
        self.assertTrue(predicate(), label)

    def send_state(self, trusted=True, **extra):
        data = dict(stamp_ns=self.t, pose_stamp_ns=self.t, trusted=trusted, has_map=True,
                    runtime_generation=1, epoch=1, state_generation=1, pose_revision=self.version)
        data.update(self.state_fields)
        data.update(extra)
        self.state.publish(String(data=json.dumps(data)))
        self.spin(0.03)

    def pair(self, points=STATIC + ADDED, z=0.125, quaternion=(0., 0., 0., 1.),
             odom_stamp=None, state=True, send_cloud=True, send_odom=True, bad_cloud=False,
             frame='map', x=0.125):
        self.t += 100_000_000
        if state:
            self.send_state()
        cloud = PointCloud2()
        cloud.header.frame_id = frame
        cloud.header.stamp = stamp(self.t)
        cloud.width, cloud.height = len(points), 1
        cloud.fields = [PointField(name=a, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                        for i, a in enumerate('xyz')]
        cloud.point_step, cloud.row_step = 12, 12 * len(points)
        cloud.data = b''.join(struct.pack('<fff', *p) for p in points)
        cloud.is_dense = True
        if bad_cloud:
            cloud.fields = cloud.fields[:2]
        odom = Odometry()
        odom.header.frame_id = 'map'
        odom.header.stamp = stamp(self.t if odom_stamp is None else odom_stamp)
        odom.child_frame_id = 'imu'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = 0.125
        odom.pose.pose.position.z = z
        q = odom.pose.pose.orientation
        q.x, q.y, q.z, q.w = quaternion
        if send_cloud:
            self.cloud.publish(cloud)
        if send_odom:
            self.odom.publish(odom)
        self.spin(0.1)
        return self.t

    def result(self, points=STATIC + ADDED, **kwargs):
        target = self.pair(points, **kwargs)
        self.wait(lambda: self.grids and stamp_ns(self.grids[-1].header.stamp) == target,
                  'current grid')
        self.wait(lambda: self.obstacles and stamp_ns(self.obstacles[-1].header.stamp) == target,
                  'current obstacles')
        return self.grids[-1]

    def valid(self):
        return bool(self.status and json.loads(self.status[-1].data)['valid'])

    @property
    def logs(self):
        # Validate actual terminal output, including raw ANSI reset sequences.
        text = ''.join(event.text.decode('utf-8', errors='replace') for event in self.captured_output)
        pattern = r'\[(INFO|WARN|ERROR)\] \[(\d+)\.(\d+)\] \[[^]]*\]: ([^\n]*)'
        return [SimpleNamespace(level=getattr(Log, level), msg=msg,
                                stamp=Time(sec=int(sec), nanosec=int(frac.ljust(9, '0'))))
                for level, sec, frac, msg in re.findall(pattern, text)]

    def test_outputs_and_failure_recovery(self, proc_output):
        self.captured_output = proc_output
        # Startup waiting and valid zero-stamped INITIALIZING must be silent.
        self.pair(state=False)
        self.assertFalse(self.grids)
        self.send_state(trusted=False, has_map=False, stamp_ns=0, state='INITIALIZING')
        self.spin(1.2)
        self.assertFalse(any(m.level in (Log.ERROR, Log.WARN) for m in self.logs
                             if '[Dynamic' in m.msg))
        # Explicit LOST is an error even before the first trustworthy localization.
        self.send_state(trusted=True, state='LOST', reason='relocalization exhausted')
        self.assertTrue(any('[Dynamic/Error] localization_lost:' in m.msg and
                            'relocalization exhausted' in m.msg for m in self.logs))
        self.assertFalse(self.grids)
        grid = self.result()
        self.assertTrue(self.valid())
        self.assertEqual(self.structured[-1].width, 6)
        self.assertEqual(self.obstacles[-1].width, 3 if self.difference_enabled else 0)
        self.assertEqual(grid.header.frame_id, 'map')
        self.assertEqual((grid.info.width, grid.info.height), (24, 24))
        self.assertEqual(set(grid.data), {0, 100} if self.difference_enabled else {0})
        self.assertEqual(self.structured[-1].header, self.obstacles[-1].header)
        self.assertEqual(self.structured[-1].header, grid.header)
        self.assertEqual(sum('[Dynamic/Output] 首帧' in m.msg for m in self.logs), 1)
        infos = self.driver.get_publishers_info_by_topic(self.output_topic('grid'))
        self.assertEqual(infos[0].qos_profile.reliability, ReliabilityPolicy.RELIABLE)
        self.assertEqual(infos[0].qos_profile.durability, DurabilityPolicy.VOLATILE)
        # Fast DDS endpoint introspection reports depth=0 (unspecified) on Humble.

        # Roll/pitch does not rotate the map-Z band; shifting IMU Z does shift it.
        normal_start = len(self.logs)
        tilted = self.result(quaternion=(0.5, 0.5, 0.5, 0.5))
        self.assertEqual(list(grid.data), list(tilted.data))
        high = self.result(z=1.125)
        self.assertTrue(all(v == 0 for v in high.data))
        self.assertEqual(self.obstacles[-1].width, 3 if self.difference_enabled else 0)  # difference retains full height

        self.assertFalse(any('[Dynamic' in m.msg for m in self.logs[normal_start:]))

        before = len(self.grids)
        recovery_start = len(self.logs)
        self.send_state(trusted=False)
        # Same ERROR is emitted once even across five seconds and changing details.
        for _ in range(5):
            self.send_state(trusted=False)
        self.spin(5.1)
        errors = [m for m in self.logs[recovery_start:]
                  if m.level == Log.ERROR and '[Dynamic/Error] localization_untrusted:' in m.msg]
        self.assertEqual(len(errors), 1)
        self.send_state(trusted=False, has_map=False, reason='map temporarily unavailable')
        self.assertEqual(sum('[Dynamic/Error] localization_untrusted:' in m.msg
                             for m in self.logs[recovery_start:]), 1)
        self.send_state()
        self.assertFalse(any('二维占据栅格输出已恢复' in m.msg
                             for m in self.logs[recovery_start:]))
        self.send_state(trusted=False)
        self.pair(state=False)
        self.assertFalse(self.valid())
        self.assertEqual(len(self.grids), before)
        self.result(STATIC)
        self.spin(.1)
        recovered = [m for m in self.logs[recovery_start:] if '二维占据栅格输出已恢复' in m.msg]
        self.assertEqual(len(recovered), 1)
        self.assertIn('generation=', recovered[0].msg)
        self.assertIn(f'source_stamp_ns={self.t}', recovered[0].msg)
        self.assertEqual(self.obstacles[-1].width, 0)  # old map was cleared

        self.result()
        silent_start = len(self.logs)
        self.version += 1
        self.result(STATIC)
        self.assertFalse(any('[Dynamic' in m.msg for m in self.logs[silent_start:]))
        self.assertEqual(self.structured[-1].width, 3)
        self.assertEqual(self.obstacles[-1].width, 0)

        for field in ('runtime_generation', 'epoch', 'state_generation'):
            self.result()
            self.state_fields[field] = 2
            self.result(STATIC)
            self.assertEqual(self.structured[-1].width, 3)
            self.assertEqual(self.obstacles[-1].width, 0)

        self.send_state(has_map=False)
        self.assertFalse(self.valid())
        self.result(STATIC)

        # Check each input stream's own steady-clock deadline independently.
        for absent in ('cloud', 'odom', 'state'):
            self.result()
            missing_start = len(self.logs)
            end = time.monotonic() + 1.3
            while time.monotonic() < end:
                self.pair(state=absent != 'state', send_cloud=absent != 'cloud',
                          send_odom=absent != 'odom')
            self.assertFalse(self.valid(), f'{absent} silence')
            self.result(STATIC)
            self.assertEqual(self.obstacles[-1].width, 0)
            if absent != 'state':
                self.assertFalse(any('[Dynamic' in m.msg for m in self.logs[missing_start:]))

        # Frozen pose stamps do not refresh the watchdog while cloud and state continue.
        frozen = self.t
        before = len(self.grids)
        end = time.monotonic() + 1.4
        while time.monotonic() < end:
            self.pair(odom_stamp=frozen)
        self.assertFalse(self.valid())
        self.assertEqual(len(self.grids), before)
        self.result(STATIC)

        # Steady-clock silence invalidates without republishing a fake fresh empty grid.
        before = len(self.grids)
        previous_stamp = json.loads(self.status[-1].data)['source_stamp_ns']
        self.spin(1.25)
        self.assertFalse(self.valid())
        self.assertEqual(len(self.grids), before)
        self.assertEqual(json.loads(self.status[-1].data)['source_stamp_ns'], previous_stamp)
        self.result(STATIC)

        # Malformed state rejects work and requires new trusted state plus new pair.
        before = len(self.grids)
        self.state.publish(String(data='{"trusted":true}'))
        self.spin(0.1)
        self.pair(state=False)
        self.assertFalse(self.valid())
        self.assertEqual(len(self.grids), before)
        self.send_state()  # Parsing can recover without a new result yet.
        self.state.publish(String(data='{"trusted":true}'))
        self.spin(.1)
        self.assertEqual(sum('[Dynamic/Error] invalid_localization_state:' in m.msg
                             for m in self.logs), 1)
        self.result(STATIC)

        # Field, header and pose validation errors stop output; valid inputs repair them.
        for bad in ({'bad_cloud': True}, {'quaternion': (0., 0., 0., 0.)}, {'frame': 'wrong'}, {'z': 3.125}):
            before = len(self.grids)
            self.pair(**bad)
            self.assertFalse(self.valid())
            self.assertEqual(len(self.grids), before)
            self.result(STATIC)

        # Input time regression invalidates even when the state stream remains live.
        before = len(self.grids)
        self.t -= 2_000_000_000
        self.pair(state=False)
        self.assertFalse(self.valid())
        self.assertEqual(len(self.grids), before)
        self.send_state()  # state watermark regression also needs acknowledgement/recovery
        self.result(STATIC)
        self.assertEqual(self.obstacles[-1].width, 0)

        # A publisher restart is an identity change even without a timestamp rollback.
        self.driver.destroy_publisher(self.cloud)
        self.cloud = self.driver.create_publisher(PointCloud2, 'cloud', 10)
        self.wait(lambda: self.cloud.get_subscription_count() == 1, 'replacement publisher')
        before = len(self.grids)
        self.pair(state=False)
        self.assertFalse(self.valid())
        self.assertEqual(len(self.grids), before)
        self.result(STATIC)
        self.assertEqual(self.obstacles[-1].width, 0)

        # Queue work then invalidate it. Nothing from the previous generation can follow
        # the invalid status, regardless of whether computation completed before the gate.
        self.result()
        for _ in range(12):
            self.pair(state=False)
            self.version += 1
            self.send_state(trusted=False)
            self.spin(0.05)
            count = len(self.grids)
            self.spin(0.08)
            self.assertEqual(len(self.grids), count)
            self.assertFalse(self.valid())
            self.result(STATIC)

        # Once history expires, an empty difference is still a newly stamped result.
        self.result()
        self.spin(0.65)
        self.result(STATIC)
        self.assertEqual(self.obstacles[-1].width, 0)

        # A pose outside the old window first recenters it without a map commit.
        count = len(self.grids)
        log_start = len(self.logs)
        self.pair(x=8.125)
        self.assertEqual(len(self.grids), count)
        self.assertFalse(self.valid())
        self.assertEqual(json.loads(self.status[-1].data)['reason'], 'waiting_for_map_commit')
        self.assertFalse(any('二维占据栅格输出已恢复' in m.msg for m in self.logs[log_start:]))
        self.result([(px + 8.0, py, pz) for px, py, pz in STATIC + ADDED], x=8.125)
        self.assertFalse(any('[Dynamic' in m.msg for m in self.logs[log_start:]))

        # No dynamic WARN remains, silent events do not cause recovery chatter.
        self.assertFalse(any(m.level == Log.WARN and '[Dynamic' in m.msg for m in self.logs))
        for reason in ('invalid_localization_state', 'invalid_cloud', 'invalid_odometry',
                       'invalid_input_header/cloud', 'processing_error', 'localization_lost',
                       'localization_untrusted', 'localization_state_timeout'):
            self.assertTrue(any(m.level == Log.ERROR and f'[Dynamic/Error] {reason}:' in m.msg
                                for m in self.logs), reason)
        for reason in ('publisher_restart', 'localization_version_changed', 'input_time_rollback',
                       'state_time_rollback', 'waiting_for_map_commit', 'input_timeout'):
            self.assertFalse(any(m.level in (Log.ERROR, Log.WARN) and f'] {reason}:' in m.msg
                                 for m in self.logs), reason)
        for m in self.logs:
            if '[Dynamic/Recovery]' in m.msg:
                self.assertEqual(m.level, Log.INFO)
                self.assertTrue(m.msg.startswith('\033[1;32m'), m.msg)
                self.assertTrue(m.msg.endswith('\033[0m'), m.msg)
        self.assertFalse(any('校验重新通过' in m.msg or '输入恢复，等待' in m.msg for m in self.logs))
