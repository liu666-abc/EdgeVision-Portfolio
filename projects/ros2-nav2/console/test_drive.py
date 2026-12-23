"""Isolated three-node test with synthetic scan. No base, no velocity requests."""
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from sensor_msgs.msg import LaserScan

from manual_input import ManualInput


def main():
    if os.getenv('ROS_DOMAIN_ID') != '110' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('requires localhost domain 110')
    rclpy.init()
    node = rclpy.create_node('drive_probe')
    manual = ManualInput(node, True)
    disabled = ManualInput(node)
    laser = node.create_publisher(LaserScan, '/scan', 1)
    scan = LaserScan(angle_min=-1., angle_increment=1., range_min=.05, range_max=8.)
    children = []

    def wait(seconds, distance=1.):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if distance is not None:
                scan.ranges = [.1, distance, .1]
                scan.header.stamp = node.get_clock().now().to_msg()
                laser.publish(scan)
            until = time.monotonic() + .035
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.005)
        assert all(p.poll() is None for p in children)
        result = manual.snapshot()
        print(result, flush=True)
        return result

    def request(target, obj=manual, delay=0.):
        obj.request(dict(target=target, sent_at=time.monotonic()-delay, confirmed=True))

    def reject(*args):
        try:
            request(*args)
        except ValueError:
            return
        raise AssertionError('unexpected acceptance')

    try:
        for pkg, exe, remaps in [
                ('evi_velocity_arbiter', 'arbiter', []),
                ('evi_safety_supervisor', 'supervisor', ['cmd_vel:=/evi_drive/guarded']),
                ('evi_output_guard', 'guard', ['__ns:=/evi_drive'])]:
            binary = Path(get_package_prefix(pkg)) / 'lib' / pkg / exe
            children.append(subprocess.Popen([str(binary), '--ros-args'] +
                            [arg for m in remaps for arg in ('-r', m)]))
        first = wait(2.)
        assert first['distance'] == 1. and first['guard'] == 'LOCKED'
        assert not node.count_publishers('/cmd_vel')
        reject('arm', disabled)
        reject('arm', manual, .2)
        reject('manual')
        assert wait(.25, .2)['safety'] == 'OBSTACLE'
        reject('arm')
        assert wait(.25, .4)['safety'] == 'OBSTACLE'
        assert wait(.25)['safety'] == 'CLEAR'
        request('arm')
        assert wait(.15)['guard'] == 'ARMED'
        request('manual')
        assert wait(.12)['control'] == 'WAIT_MANUAL'
        reject('nav')
        assert wait(.4)['control'] == 'MANUAL_TIMEOUT'
        request('nav')
        assert wait(.15)['control'] == 'WAIT_NAV'
        assert wait(.55)['control'] == 'NAV_TIMEOUT'
        request('lock')
        locked = wait(.25)
        assert locked['control'] == 'STOPPED' and locked['guard'] == 'LOCKED'
        stale = wait(.55, None)
        assert stale['distance'] is None and stale['safety'] == 'SCAN_TIMEOUT'
        reject('arm')
        print('PASS isolated drive')
    finally:
        for p in children:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in children:
            p.wait(timeout=6)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
