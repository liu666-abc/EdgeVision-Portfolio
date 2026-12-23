"""Manual requests only. Ownership and output arming are external operations."""
import time

from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger


class ManualInput:
    def __init__(self, node):
        self.log = node.get_logger()
        self.pub = node.create_publisher(Twist, '/cmd_vel_manual', 1)
        if self.pub.topic_name != '/cmd_vel_manual':
            raise RuntimeError('unsafe manual topic remap')
        self.stop_clients = [node.create_client(Trigger, name)
                             for name in ('/evi/stop', '/evi_drive/disarm')]
        self.control = self.guard = ('', 0.)
        self.last = 0.
        self.subs = [
            node.create_subscription(String, topic, self.listener(field), 1)
            for topic, field in [('/evi/control_state', 'control'),
                                 ('/evi_drive/guard_state', 'guard')]]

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
                client.call_async(Trigger.Request()).add_done_callback(self.check_stop)
            except Exception as exc:
                self.log.error(f'{client.srv_name}: {exc}')

    def check_stop(self, future):
        try:
            if not future.result().success:
                raise RuntimeError('stop rejected')
        except Exception as exc:
            self.log.error(f'stop not confirmed: {exc}')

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
