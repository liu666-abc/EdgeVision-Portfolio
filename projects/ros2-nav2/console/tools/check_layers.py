"""Board-only fixture. Imports existing classes without starting a ROS node."""
import math
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace as Box
import unittest

sys.path.insert(0, str(Path(sys.argv.pop(1)).resolve() if len(sys.argv)>1 else Path(__file__).resolve().parents[1]))
import ros_bridge_process as bridge
import server
from geometry_msgs.msg import PoseStamped, TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path as Route
from sensor_msgs.msg import LaserScan


class Layers(unittest.TestCase):
    def setUp(self):
        self.n = n = Box(tf_edges={}, tf_received={}, tf_lock=threading.RLock(),
                         pose={}, map_frame='map', base_frame='base_footprint',
                         callback_counts={'scan': 0}, scene_revision=0)
        for name in ['record_tf', 'fresh_edges', 'path_points', 'on_scan', 'on_amcl_pose']:
            if hasattr(bridge.BridgeNode, name):
                setattr(n, name, getattr(bridge.BridgeNode, name).__get__(n))
        self.edge('map', 'odom_combined', 2., math.pi/2)
        self.edge('odom_combined', 'base_footprint', 1., 0.)

    def edge(self, a, b, x, yaw, static=False):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = a, b
        t.transform.translation.x = x
        t.transform.rotation.z = math.sin(yaw/2)
        t.transform.rotation.w = math.cos(yaw/2)
        msg = Box(transforms=[t])
        if static and hasattr(self.n,'fresh_edges'):
            self.n.record_tf(msg, static=True)
        else:
            self.n.record_tf(msg)

    def project(self, frame):
        msg = Route()
        msg.header.frame_id = frame
        p = PoseStamped()
        p.pose.position.x = 1.
        msg.poses.append(p)
        if not hasattr(self.n, 'fresh_edges'):
            return bridge.BridgeNode.path_points(msg)
        return self.n.path_points(msg)

    def test_local(self):
        self.assertEqual(self.project('/odom_combined'), [[2., 1.]])

    def test_map(self):
        self.assertEqual(self.project('map'), [[1., 0.]])

    def test_missing(self):
        self.assertEqual(self.project('unknown'), [])

    def test_unrelated(self):
        previous = self.n.pose['updated']
        self.edge('camera', 'optical', 1., 0.)
        self.assertEqual(previous, self.n.pose['updated'])

    def test_slow_edge_controls_age(self):
        stamp = time.monotonic() - 1
        self.n.tf_received['map', 'odom_combined'] = stamp
        self.edge('odom_combined', 'base_footprint', 2., 0.)
        self.assertEqual(self.n.pose['updated'], stamp)

    def test_amcl_does_not_jump(self):
        p = PoseWithCovarianceStamped()
        p.header.frame_id = 'map'
        self.n.on_amcl_pose(p)
        self.assertEqual(self.n.pose['x'], 2.)

    def test_scan(self):
        self.edge('base_footprint', 'laser', .1, 0., True)
        s = LaserScan()
        s.header.frame_id = 'laser'
        s.range_max, s.ranges = 10., [1.]
        self.n.on_scan(s)
        self.assertEqual(self.n.scan_map, [[2., 2.1]])
        self.n.tf_received['map', 'odom_combined'] = time.monotonic()-2
        self.n.on_scan(s)
        self.assertFalse(self.n.scan_transformed)
        self.assertTrue(self.n.scan_polar)

    def test_scene_is_not_scan(self):
        store = server.StateStore(server.DEFAULT_CONFIG)
        process = server.RosBridgeProcess(store, server.DEFAULT_CONFIG)
        store.set_sensor_ages(scan_age_ms=2000)
        process._handle_event({'type':'scene', 'scan':[], 'local_path':[[1,2]]})
        self.assertGreaterEqual(store.snapshot_telemetry()['sensor_age_ms']['scan'], 1999)


if __name__ == '__main__':
    unittest.main(verbosity=2)
