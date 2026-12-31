"""Nav2 Humble regression check with six synthetic PGM pixels, no robot required."""
import os
from pathlib import Path
import signal
import subprocess as sp
import tempfile
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile


def read_cells(config, index):
    topic = f'/test_grid_{index}'
    name = f'/grid_loader_{index}'
    n = rclpy.create_node(f'check_grid_{index}')
    received = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(OccupancyGrid, topic, received.append, qos)
    prefix = sp.check_output(['ros2', 'pkg', 'prefix', 'nav2_map_server'], text=True).strip()
    proc = sp.Popen([prefix + '/lib/nav2_map_server/map_server', '--ros-args',
                     '-r', '__node:=' + name[1:], '-r', 'map:=' + topic,
                     '-p', 'yaml_filename:=' + str(config)])
    try:
        for action in ('configure', 'activate'):
            sp.run(['ros2', 'lifecycle', 'set', name, action], check=True, timeout=15)
        deadline = time.monotonic() + 5
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(n, timeout_sec=.1)
        if not received or n.count_publishers(topic) != 1:
            raise RuntimeError('missing or ambiguous map')
        return list(received[-1].data)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except sp.TimeoutExpired:
                proc.terminate()
                proc.wait(timeout=3)
        n.destroy_node()


def main():
    if os.getenv('ROS_DOMAIN_ID') != '84' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('Use a dedicated local ROS domain (84)')
    if sp.check_output(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '1']).strip():
        raise SystemExit('Domain already in use')
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            # PGM is top-down, OccupancyGrid starts with the bottom row.
            Path(tmp, 'tiny.pgm').write_bytes(b'P5\n3 2\n255\n'+bytes([0,205,254,205,254,0]))
            for i, (threshold, unknown) in enumerate([(0.25, 0), (0.19, -1)]):
                config = Path(tmp, 'tiny.yaml')
                config.write_text('image: tiny.pgm\nmode: trinary\nresolution: 0.05\n'
                                  'origin: [0., 0., 0.]\nnegate: 0\noccupied_thresh: 0.65\n'
                                  f'free_thresh: {threshold}\n')
                cells = read_cells(config, i)
                print(threshold, cells, flush=True)
                if cells != [unknown, 0, 100, 100, unknown, 0]:
                    raise RuntimeError('unexpected classification or orientation')
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
