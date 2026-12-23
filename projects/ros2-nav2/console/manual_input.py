"""Manual input and explicit control requests. No automatic arming."""
import math
import time

from geometry_msgs.msg import Twist
from std_msgs.msg import String, Float32
from std_srvs.srv import Trigger


class ManualInput:
    def __init__(self, node, enabled=False):
        self.enabled = enabled is True
        self.clients = {key: node.create_client(Trigger, path) for key, path in
                        [('arm', '/evi_drive/arm'), ('manual', '/evi/enable_manual'),
                         ('nav', '/evi/enable_nav')]} if self.enabled else {}
        self.log = node.get_logger()
        self.pub = node.create_publisher(Twist, '/cmd_vel_manual', 1)
        if self.pub.topic_name != '/cmd_vel_manual':
            raise RuntimeError('unsafe manual topic remap')
        self.stop_clients = [node.create_client(Trigger, name)
                             for name in ('/evi/stop', '/evi_drive/disarm')]
        self.control = self.guard = self.safety = ('', 0.)
        self.distance = (None, 0.)
        self.last = 0.
        self.subs = [
            node.create_subscription(String, topic, self.listener(field), 1)
            for topic, field in [('/evi/control_state', 'control'),
                                 ('/evi/safety_state', 'safety'),
                                 ('/evi_drive/guard_state', 'guard')]]
        self.subs.append(node.create_subscription(
            Float32, '/evi/front_distance_m', self.listener('distance'), 1))

    def snapshot(self):
        now = time.monotonic()
        result = {'enabled': self.enabled, 'expires': now + .15}
        for key in ('control', 'guard', 'safety', 'distance'):
            value, stamp = getattr(self, key)
            if key == 'distance' and (value is None or not math.isfinite(value) or value <= 0):
                value = None
            result[key] = value if 0 <= now - stamp < .15 else None
            if result[key] is not None:
                result['expires'] = min(result['expires'], stamp + .15)
        if result['safety'] in (None, 'NO_SCAN', 'INVALID_SCAN', 'SCAN_TIMEOUT'):
            result['distance'] = None
        return result

    def request(self, command):
        target = command['target']
        if target == 'lock':
            self.stop()
            return
        status = self.snapshot()
        if not (target in self.clients and command.get('confirmed') is True
                and 0 <= time.monotonic() - command['sent_at'] < .15
                and status['control'] in ('DISARMED', 'STOPPED', 'RELEASED',
                                          'MANUAL_TIMEOUT', 'NAV_TIMEOUT')
                and status['guard'] == ('LOCKED' if target == 'arm' else 'ARMED')
                and status['safety'] == 'CLEAR' and status['distance'] is not None):
            raise ValueError('control request blocked by safety interlock')
        client = self.clients[target]
        if not client.service_is_ready():
            raise RuntimeError('control service unavailable')
        client.call_async(Trigger.Request()).add_done_callback(self.check_service)

    def listener(self, field):
        def update(msg):
            setattr(self, field, (msg.data, time.monotonic()))
        return update

    def release(self):
        self.last = 0.
        self.pub.publish(Twist())

    def stop(self):
        self.release()
        for client in self.stop_clients:
            try:
                if not client.service_is_ready():
                    raise RuntimeError('unavailable')
                client.call_async(Trigger.Request()).add_done_callback(self.check_service)
            except Exception as exc:
                self.log.error(f'{client.srv_name}: {exc}')

    def check_service(self, future):
        try:
            if not future.result().success:
                raise RuntimeError('control request rejected')
        except Exception as exc:
            self.log.error(f'control request not confirmed: {exc}')

    def send(self, command):
        now = time.monotonic()
        x, z, stamp = (command.get(k) for k in ('linear_x', 'angular_z', 'sent_at'))
        if x == z == 0:
            self.release()
            return
        control, tc = self.control
        guard, tg = self.guard
        if not (all(type(v) in (float, int) for v in (x, z, stamp))
                and 0 < x <= .12 and -.45 <= z <= .45
                and 0 <= now - stamp < .15
                and control in ('WAIT_MANUAL', 'MANUAL') and guard == 'ARMED'
                and 0 <= now - tc < .15 and 0 <= now - tg < .15):
            self.release()
            raise ValueError('manual request blocked: check limits, freshness, ownership and guard')
        msg = Twist()
        msg.linear.x, msg.angular.z = float(x), float(z)
        self.pub.publish(msg)
        self.last = now

    def poll(self):
        if self.last and time.monotonic() - self.last >= .35:
            self.release()
