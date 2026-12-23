"""Run only in a dedicated local ROS domain without any vehicle nodes."""
import asyncio
import os
from pathlib import Path
import time

from aiohttp.test_utils import TestClient, TestServer
import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Float32
from std_srvs.srv import Trigger

import server
from ros_bridge_process import BridgeNode


async def exercise(embedded):
    cfg = server._load_config(Path(__file__).with_name('config.example.json'))
    cfg['guarded_controls'] = True
    state = server.StateStore(cfg)
    transport = server.RosBridge(state, cfg)
    node = transport._make_node() if embedded else BridgeNode(cfg)
    if not embedded:
        transport.commands = node.commands
    else:
        # Drive command consumption explicitly, as for the standalone bridge.
        node.control_stop_event.set()
        node.control_thread.join(timeout=1)
        assert not node.control_thread.is_alive()
    observer = rclpy.create_node('mock_control')
    ex = SingleThreadedExecutor()
    ex.add_node(observer)
    ex.add_node(node)
    received, stops = [], []
    observer.create_subscription(Twist, '/cmd_vel_manual', received.append, 10)
    ctrl = observer.create_publisher(String, '/evi/control_state', 1)
    guard = observer.create_publisher(String, '/evi_drive/guard_state', 1)
    safety = observer.create_publisher(String, '/evi/safety_state', 1)
    distance = observer.create_publisher(Float32, '/evi/front_distance_m', 1)
    approvals = []
    def approve(request, response):
        approvals.append('manual')
        response.success = True
        return response
    observer.create_service(Trigger, '/evi/enable_manual', approve)
    for name in ('/evi/stop', '/evi_drive/disarm'):
        def callback(request, response, key=name):
            stops.append(key)
            response.success = True
            return response
        observer.create_service(Trigger, name, callback)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            ex.spin_once(timeout_sec=.005)

    def ready(mode='WAIT_MANUAL', lock='ARMED'):
        ctrl.publish(String(data=mode))
        guard.publish(String(data=lock))
        safety.publish(String(data='CLEAR'))
        distance.publish(Float32(data=1.0))
        spin(.04)

    class Manager:
        stopped = False
        def is_running(self, name):
            return name == 'mapping_start'

        def stop_process(self, name):
            self.stopped = True
            return {}

    manager = Manager()
    app = server.create_app(cfg, state, manager, transport, None, Path(__file__).parent)
    async with TestClient(TestServer(app)) as client:
        async def send(action='teleop', **fields):
            body = dict(action=action, safety_confirmed=True, linear_x=.06, angular_z=.1)
            body.update(fields)
            return await client.post('/api/command', json=body)

        spin(.7)
        assert observer.count_publishers('/cmd_vel') == 0
        assert observer.count_subscribers('/cmd_vel_manual') == 1
        assert (await send(safety_confirmed=False)).status == 409
        assert (await send(linear_x=.13)).status == 400
        assert transport.commands.empty()
        for action in ('mapping_start', 'navigation_start'):
            assert (await send(action, safety_confirmed=False)).status == 409
            assert (await send(action)).status == 503
        state.set_ros_connected(True)
        assert (await send('navigation_start')).status == 409
        mapping = cfg['operations']['mapping_start']
        original = mapping['command']
        mapping['command'] = ['bash', 'start_mapping_app.sh']
        assert (await send('mapping_start')).status == 409
        mapping['command'] = original
        assert transport.commands.empty()
        assert (await send('drive_control', target='manual', safety_confirmed=False)).status == 409
        assert (await send('drive_control', target='nav')).status == 409
        assert (await send('drive_control', target='bad')).status == 400
        ready('STOPPED')
        state.set_ros_connected(True)
        state.set_drive(node.manual.snapshot())
        assert state.snapshot_telemetry()['drive']['distance'] == 1.
        assert (await send('drive_control', target='manual')).status == 202
        node.process_commands()
        spin(.2)
        assert approvals == ['manual']
        assert not state.snapshot_telemetry()['drive']
        for mode, lock, delay, expected in [
                ('NAV','ARMED',0,0.), ('WAIT_MANUAL','LOCKED',0,0.),
                ('WAIT_MANUAL','ARMED',.2,0.), ('WAIT_MANUAL','ARMED',0,.06),
                ('MANUAL','ARMED',0,.06)]:
            assert (await send()).status == 202
            spin(delay)
            ready(mode, lock)
            received.clear()
            node.process_commands()
            spin(.04)
            assert received and received[-1].linear.x == expected, (mode, lock, received)
        spin(.36)
        node.manual.poll()
        spin(.05)
        assert received[-1] == Twist()
        ready()
        assert (await send(linear_x=0., angular_z=0.)).status == 202
        received.clear()
        node.process_commands()
        spin(.04)
        assert received == [Twist()] and not stops
        result = await (await send('safe_stop')).json()
        assert result['stop_confirmed'] is False
        node.process_commands()
        spin(.3)
        assert sorted(stops) == ['/evi/stop','/evi_drive/disarm'], stops
        manager.stopped = False
        def disconnected(command):
            raise RuntimeError('offline')
        transport.submit = disconnected
        assert (await send('safe_stop')).status == 503 and manager.stopped
        assert not observer.count_publishers('/cmd_vel')
        print('PASS', 'embedded' if embedded else 'standalone', flush=True)
    ex.shutdown()
    node.destroy_node()
    observer.destroy_node()


if __name__ == '__main__':
    if os.environ.get('ROS_DOMAIN_ID') != '109' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('requires isolated localhost domain 109')
    rclpy.init()
    try:
        for embedded in (False, True):
            asyncio.run(exercise(embedded))
    finally:
        rclpy.shutdown()
