"""统一入口四种开关组合、命名空间、旧入口别名及先验资源按需解析。"""
import atexit
import importlib.util
from pathlib import Path
import struct
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from launch import LaunchContext, LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace
import launch_testing.actions
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
import yaml

SHARE = Path(get_package_share_directory('ly_sensing'))
CASES = ('d0_t0', 'd0_t1', 'd1_t0', 'd1_t1')


def load_launch():
    spec = importlib.util.spec_from_file_location('unified_launch',
                                                SHARE / 'launch/ly_sensing.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def write_config(path, parameters, selector='/**'):
    path.write_text(yaml.safe_dump({selector: {'ros__parameters': parameters}}))
    return str(path)


def generate_test_description():
    directory = tempfile.TemporaryDirectory(prefix='unified-launch-')
    atexit.register(directory.cleanup)
    base = Path(directory.name)
    groups = []
    for case in CASES:
        dynamic, terrain = case[1] == '1', case[4] == '1'
        namespace = f'/unified_{case}'
        dynamic_path = write_config(base / f'{case}-dynamic.yaml', {
            'dynamic.enabled': dynamic, 'dynamic.difference_enabled': False,
            # 无论总开关还是差分开关关闭，都不应解析这个不存在的包。
            'dynamic.prior_pcd': 'package://missing_unified_launch_prior/map.pcd',
            'dynamic.z_min_offset_m': -0.15, 'dynamic.z_max_offset_m': 1.2,
        })
        terrain_values = yaml.safe_load((SHARE / 'config/terrain.yaml').read_text())
        terrain_values['/**']['ros__parameters']['terrain']['enabled'] = terrain
        terrain_path = base / f'{case}-terrain.yaml'
        terrain_path.write_text(yaml.safe_dump(terrain_values))
        input_path = write_config(base / f'{case}-input.yaml', {
            'input.cloud_topic': f'{namespace}/cloud',
            'input.odom_topic': f'{namespace}/odom', 'input.odom_child_frame': 'imu',
            'input.lidar_frame': 'imu',
        })
        map_path = write_config(base / f'{case}-map.yaml', {
            'map.integration_frame': 'map', 'map.size': [4.0, 4.0, 4.0],
            'map.raycasting.enabled': False,
        })
        vis_path = write_config(base / f'{case}-vis.yaml', {
            'visualization.enabled': True, 'visualization.range': [2.0, 2.0, 2.0],
            'visualization.output_frame': 'map',
        })
        # 一种组合经旧入口转发，其余直接进入统一入口。
        entry = 'dynamic_obstacles.launch.py' if case == 'd1_t0' else 'ly_sensing.launch.py'
        include = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(SHARE / 'launch' / entry)),
            launch_arguments={'input_config': input_path, 'mapping_config': map_path,
                              'visualization_config': vis_path, 'dynamic_config': dynamic_path,
                              'terrain_config': str(terrain_path), 'use_sim_time': 'true'}.items())
        groups.append(GroupAction([PushRosNamespace(namespace), include]))
    return LaunchDescription([*groups, launch_testing.actions.ReadyToTest()])


class TestLaunchSelection(unittest.TestCase):
    def test_scope_types_and_prior_resolution(self):
        launch = load_launch()
        with tempfile.TemporaryDirectory(prefix='launch-switches-') as directory:
            base = Path(directory)
            context = LaunchContext()
            context.launch_configurations.update({
                f'{name}_config': str(SHARE / 'config' / filename)
                for name, filename in [('input', 'input.yaml'), ('mapping', 'mapping.yaml'),
                    ('visualization', 'visualization.yaml'), ('dynamic', 'dynamic_obstacles.yaml'),
                    ('terrain', 'terrain.yaml')]
            })
            context.launch_configurations.update(ros_namespace='/selected', use_sim_time='false')
            dynamic_path = base / 'dynamic.yaml'
            terrain_path = base / 'terrain.yaml'
            context.launch_configurations['dynamic_config'] = str(dynamic_path)
            context.launch_configurations['terrain_config'] = str(terrain_path)
            write_config(dynamic_path, {'dynamic.enabled': True, 'dynamic.difference_enabled': True,
                                       'dynamic.prior_pcd': 'package://ly_sensing/README.md'},
                         '/selected/ly_sensing')
            write_config(terrain_path, {'terrain.enabled': False})
            nodes = [x for x in launch.launch_nodes(context) if isinstance(x, Node)]
            self.assertEqual([n.node_executable for n in nodes], ['dynamic_obstacles_node'])
            parameters = launch.read_parameters(context, ('dynamic_config',), 'ly_sensing')
            self.assertTrue(parameters['dynamic.enabled'])
            # 不匹配节点的配置不会意外开启功能。
            context.launch_configurations['ros_namespace'] = '/other'
            nodes = [x for x in launch.launch_nodes(context) if isinstance(x, Node)]
            self.assertEqual([n.node_executable for n in nodes], ['ly_sensing_node'])
            for name, target in [('dynamic.enabled', dynamic_path), ('terrain.enabled', terrain_path)]:
                write_config(dynamic_path, {'dynamic.enabled': False})
                write_config(terrain_path, {'terrain.enabled': False})
                write_config(target, {name: 1})
                with self.assertRaisesRegex(RuntimeError, name):
                    launch.launch_nodes(context)
            write_config(dynamic_path, {'dynamic.enabled': True, 'dynamic.difference_enabled': True,
                                       'dynamic.prior_pcd': 'package://ly_sensing'})
            write_config(terrain_path, {'terrain.enabled': False})
            with self.assertRaisesRegex(RuntimeError, 'dynamic.prior_pcd'):
                launch.launch_nodes(context)

    def test_four_combinations_create_only_requested_nodes(self):
        rclpy.init()
        try:
            driver = rclpy.create_node('unified_launch_driver')
            try:
                expected = {(f'/unified_{case}', 'ly_sensing') for case in CASES}
                expected |= {(f'/unified_{case}', 'terrain_analysis') for case in CASES if case[4] == '1'}
                deadline = time.monotonic() + 15.0
                while time.monotonic() < deadline:
                    found = {(namespace, name) for name, namespace in driver.get_node_names_and_namespaces()
                             if namespace.startswith('/unified_')}
                    if found == expected:
                        break
                    rclpy.spin_once(driver, timeout_sec=0.05)
                self.assertEqual(found, expected)
                for case in CASES:
                    namespace = f'/unified_{case}'
                    dynamic, terrain = case[1] == '1', case[4] == '1'
                    self.assertEqual(driver.count_publishers(f'{namespace}/ly_sensing/dynamic/grid'),
                                     int(dynamic))
                    self.assertEqual(driver.count_publishers(f'{namespace}/ly_sensing/map/occ'),
                                     int(not dynamic))
                    self.assertEqual(driver.count_publishers(f'{namespace}/ly_sensing/terrain/grid'),
                                     int(terrain))
                    self.assertEqual(driver.count_subscribers(f'{namespace}/cloud'), 1 + int(terrain))
                    for node_name in ['ly_sensing'] + (['terrain_analysis'] if terrain else []):
                        client = driver.create_client(GetParameters, f'{namespace}/{node_name}/get_parameters')
                        self.assertTrue(client.wait_for_service(timeout_sec=5))
                        future = client.call_async(GetParameters.Request(names=['use_sim_time']))
                        rclpy.spin_until_future_complete(driver, future, timeout_sec=5)
                        self.assertTrue(future.result().values[0].bool_value)
                        driver.destroy_client(client)
                # 直接上游输入驱动两个已启用地形节点，无需定位状态或建图提交。
                received = {case: [] for case in CASES if case[4] == '1'}
                publishers = []
                for case in received:
                    ns = f'/unified_{case}'
                    driver.create_subscription(PointCloud2, f'{ns}/ly_sensing/terrain/grid',
                                               received[case].append, qos_profile_sensor_data)
                    publishers.append((driver.create_publisher(PointCloud2, f'{ns}/cloud', qos_profile_sensor_data),
                                       driver.create_publisher(Odometry, f'{ns}/odom', qos_profile_sensor_data)))
                cloud = PointCloud2()
                cloud.header.frame_id = 'map'
                cloud.header.stamp = Time(sec=100)
                cloud.height, cloud.width, cloud.point_step, cloud.row_step = 1, 9, 12, 108
                cloud.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                                for i, name in enumerate('xyz')]
                cloud.data = b''.join(struct.pack('<fff', 0.2 + 0.05*i, 0.2 + 0.05*j, 0.0)
                                      for i in range(3) for j in range(3))
                odom = Odometry()
                odom.header, odom.child_frame_id = cloud.header, 'imu'
                odom.pose.pose.orientation.w = 1.0
                deadline = time.monotonic() + 8.0
                while time.monotonic() < deadline and not all(received.values()):
                    for cloud_pub, odom_pub in publishers:
                        cloud_pub.publish(cloud)
                        odom_pub.publish(odom)
                    rclpy.spin_once(driver, timeout_sec=0.05)
                for messages in received.values():
                    self.assertTrue(messages)
                    self.assertEqual(messages[-1].header.stamp.sec, 100)
                    self.assertEqual(messages[-1].point_step, 24)
            finally:
                driver.destroy_node()
        finally:
            rclpy.shutdown()
