"""Inspect only the three EVI nodes in an isolated local domain."""
import os
from pathlib import Path
import runpy
import sys
from unittest.mock import patch
import time

import rclpy
from geometry_msgs.msg import Twist
from launch import LaunchDescription, LaunchService
from launch.actions import OpaqueFunction, Shutdown, TimerAction
from launch_ros.actions import Node, SetRemap


def inspect_graph(context):
    rclpy.init()
    observer = rclpy.create_node('route_observer')
    samples = []
    observer.create_subscription(Twist, '/evi_drive/guard_output', samples.append, 10)
    try:
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            rclpy.spin_once(observer, timeout_sec=.1)
        a, s, g = 'evi_velocity_arbiter', 'evi_safety_supervisor', 'evi_output_guard'
        for topic, pub, sub in [
                ('/cmd_vel_nav', [], [a]), ('/cmd_vel_manual', [], [a]),
                ('/cmd_vel_raw', [a], [s]), ('/scan', [], [s]),
                ('/evi_drive/guarded', [s], [g]),
                ('/evi_drive/guard_output', [g], ['route_observer']),
                ('/cmd_vel', [], [])]:
            actual = ([x.node_name for x in observer.get_publishers_info_by_topic(topic)],
                      [x.node_name for x in observer.get_subscriptions_info_by_topic(topic)])
            print(topic, actual, flush=True)
            if actual != (pub, sub):
                raise RuntimeError(topic)
        if len(samples) < 10 or any(msg != Twist() for msg in samples):
            raise RuntimeError('missing or nonzero guard output')
        print('PASS zero samples', len(samples), flush=True)
    finally:
        observer.destroy_node()
        rclpy.shutdown()
    return [Shutdown(reason='inspection complete')]


if __name__ == '__main__':
    if os.getenv('ROS_LOCALHOST_ONLY') != '1' or os.getenv('ROS_DOMAIN_ID') != '108':
        raise SystemExit('require localhost domain 108')
    mode = sys.argv[1]
    entry = {'mapping': 'evi_mapping_bringup.launch.py',
             'navigation': 'evi_nav_bringup.launch.py'}[mode]
    directory = Path(__file__).resolve().parent
    if not (directory / entry).is_file():
        directory = directory.parent / 'launch'
    source = runpy.run_path(str(directory / entry))
    with patch('launch_ros.actions.Node', wraps=Node) as nodes, \
            patch('launch_ros.actions.SetRemap', wraps=SetRemap) as remaps:
        actions = source['generate_launch_description']().entities
    specs = [call.kwargs for call in nodes.call_args_list]
    base, = [s for s in specs if s['package'] == 'turn_on_wheeltec_robot']
    assert base['remappings'] == [('/cmd_vel', '/evi_drive/guard_output')]
    assert sum(s['package'] == 'slam_toolbox' for s in specs) == int(mode == 'mapping')
    if mode == 'navigation':
        remaps.assert_called_once_with(src='/cmd_vel', dst='/cmd_vel_nav')
    else:
        remaps.assert_not_called()
    allowed = {'evi_velocity_arbiter': 'arbiter', 'evi_safety_supervisor': 'supervisor',
               'evi_output_guard': 'guard'}
    selected = []
    for action in actions:
        if type(action) is Node and action.node_package in allowed:
            if action.node_executable != allowed.pop(action.node_package):
                raise RuntimeError('unexpected executable')
            selected.append(action)
    if allowed:
        raise RuntimeError(allowed)
    service = LaunchService()
    selected.append(TimerAction(period=2., actions=[OpaqueFunction(function=inspect_graph)]))
    service.include_launch_description(LaunchDescription(selected))
    raise SystemExit(service.run())
