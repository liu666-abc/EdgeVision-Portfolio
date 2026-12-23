import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Float32
import math
from rclpy.qos import qos_profile_sensor_data


def test_isolated_pipeline():
    os.environ.update(ROS_DOMAIN_ID='87', ROS_LOCALHOST_ONLY='1')
    pkg = 'evi_safety_supervisor'
    exe = Path(get_package_prefix(pkg)) / 'lib' / pkg / 'supervisor'
    yaml = Path(get_package_share_directory(pkg)) / 'config' / 'safety.yaml'
    ns = '/evi_test_' + str(os.getpid())
    rclpy.init()
    n = rclpy.create_node('probe', namespace=ns)
    states, speeds = [], []
    ranges = []
    n.create_subscription(Float32, 'evi/front_distance_m', lambda m: ranges.append(m.data), 10)
    n.create_subscription(String, 'evi/safety_state', lambda m: states.append(m.data), 10)
    n.create_subscription(Twist, 'cmd_vel', lambda m: speeds.append(m), 10)
    laser = n.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
    raw = n.create_publisher(Twist, 'cmd_vel_raw', 1)
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = 0.1, 0.2
    scan = LaserScan()
    scan.angle_increment = 0.01
    scan.range_min, scan.range_max = 0.05, 10.0
    p = subprocess.Popen([str(exe), '--ros-args', '-r', '__ns:=' + ns,
                          '--params-file', str(yaml)])

    def check(reason, distance=None, send=True):
        states.clear()
        ranges.clear()
        speeds.clear()
        until = time.monotonic() + 4
        expected = cmd if reason == 'CLEAR' else Twist()
        while time.monotonic() < until:
            assert p.poll() is None
            if distance is not None:
                scan.ranges = [distance]
                scan.header.stamp = n.get_clock().now().to_msg()
                laser.publish(scan)
            if send:
                raw.publish(cmd)
            rclpy.spin_once(n, timeout_sec=0.025)
            correct = ranges and (math.isnan(ranges[-1]) if distance is None or math.isnan(distance)
                                  else math.isclose(ranges[-1], distance, abs_tol=1e-5))
            if correct and states[-3:] == [reason]*3 and speeds[-3:] == [expected]*3:
                return
        raise AssertionError((reason, states[-3:], speeds[-1:]))

    try:
        check('NO_SCAN', send=False)
        check('OBSTACLE', 0.38, False)
        check('OBSTACLE', 0.50, False)
        check('NO_CMD', 1.0, False)
        check('CLEAR', 1.0)
        check('OBSTACLE', 0.2)
        check('OBSTACLE', 0.4)
        check('CLEAR', 0.6)
        check('INVALID_SCAN', float('nan'))
        check('SCAN_TIMEOUT')
        check('CMD_TIMEOUT', 1.0, False)
    finally:
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=4)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
        n.destroy_node()
        rclpy.shutdown()
