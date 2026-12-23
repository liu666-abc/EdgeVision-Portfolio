import os
import signal
import subprocess
import time
from contextlib import ExitStack
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger


def shutdown(p):
    if p.poll() is None:
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=4)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()


def test_offline_chain():
    os.environ.update(ROS_DOMAIN_ID='88', ROS_LOCALHOST_ONLY='1')
    ns = '/evi_mux_test_' + str(os.getpid())
    with ExitStack() as cleanup:
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        n = rclpy.create_node('probe', namespace=ns)
        cleanup.callback(n.destroy_node)

        def start(pkg, exe):
            binary = Path(get_package_prefix(pkg)) / 'lib' / pkg / exe
            p = subprocess.Popen([str(binary), '--ros-args', '-r', '__ns:=' + ns])
            cleanup.callback(shutdown, p)
            return p

        mux = start('evi_velocity_arbiter', 'arbiter')
        gate = start('evi_safety_supervisor', 'supervisor')
        nav = n.create_publisher(Twist, 'cmd_vel_nav', 1)
        manual = n.create_publisher(Twist, 'cmd_vel_manual', 1)
        laser = n.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        states, safety, speeds, raw = [], [], [], []
        n.create_subscription(String, 'evi/control_state', lambda m: states.append(m.data), 10)
        n.create_subscription(String, 'evi/safety_state', lambda m: safety.append(m.data), 10)
        n.create_subscription(Twist, 'cmd_vel', speeds.append, 10)
        n.create_subscription(Twist, 'cmd_vel_raw', raw.append, 10)
        clients = {k: n.create_client(Trigger, 'evi/' + k)
                   for k in ['enable_nav', 'enable_manual', 'stop']}
        for client in clients.values():
            assert client.wait_for_service(timeout_sec=5)
        scan = LaserScan()
        scan.angle_increment, scan.range_min, scan.range_max = .01, .05, 10.
        a, b, zero = Twist(), Twist(), Twist()
        a.linear.x, a.angular.z = .10, .20
        b.linear.x, b.angular.z = .06, -.10

        def call(k, accepted=True):
            future = clients[k].call_async(Trigger.Request())
            rclpy.spin_until_future_complete(n, future, timeout_sec=2)
            assert future.done() and future.result().success == accepted

        def check(mode, expected, safe='CLEAR', distance=1., send_nav=True,
                  hand=None, stopped=False):
            for queue in (states, safety, speeds, raw):
                queue.clear()
            until = time.monotonic() + 4
            next_send = 0
            while time.monotonic() < until:
                assert gate.poll() is None and (stopped or mux.poll() is None)
                if time.monotonic() >= next_send:
                    next_send = time.monotonic() + .025
                    scan.ranges = [distance]
                    scan.header.stamp = n.get_clock().now().to_msg()
                    laser.publish(scan)
                    if send_nav:
                        nav.publish(a)
                    if hand is not None:
                        manual.publish(hand)
                rclpy.spin_once(n, timeout_sec=.01)
                source = {'NAV': a, 'MANUAL': b}.get(mode, zero)
                if ((stopped or (states[-3:] == [mode]*3 and raw[-3:] == [source]*3))
                        and safety[-3:] == [safe]*3 and speeds[-3:] == [expected]*3):
                    return
            raise AssertionError((mode, states[-3:], safety[-3:], raw[-1:], speeds[-1:]))

        check('DISARMED', zero)
        call('enable_nav')
        check('NAV', a)
        check('NAV', zero, 'OBSTACLE', .2)
        check('NAV', zero, 'OBSTACLE', .4)
        check('NAV', a, distance=.6)
        call('enable_manual')
        check('MANUAL', b, hand=b)
        call('enable_nav', False)
        check('MANUAL', b, hand=b)
        check('RELEASED', zero, hand=zero)
        check('RELEASED', zero, hand=b)
        call('enable_manual')
        check('MANUAL', b, hand=b)
        check('MANUAL_TIMEOUT', zero)
        call('enable_nav')
        check('NAV', a)
        call('stop')
        check('STOPPED', zero, hand=b)
        call('enable_nav')
        check('NAV', a)
        check('NAV_TIMEOUT', zero, send_nav=False)
        check('NAV_TIMEOUT', zero)
        call('enable_nav')
        check('NAV', a)
        shutdown(mux)
        check(None, zero, safe='CMD_TIMEOUT', stopped=True)
