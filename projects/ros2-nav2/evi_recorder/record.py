"""Bounded, passive ROS 2 Humble recorder. No command or action clients."""
import argparse
import json
from pathlib import Path
import shutil
import time

TOPICS = {
    '/scan': ('sensor_msgs/msg/LaserScan', .30),
    '/odom_combined': ('nav_msgs/msg/Odometry', .5),
    '/amcl_pose': ('geometry_msgs/msg/PoseWithCovarianceStamped', 3.),
    '/tf': ('tf2_msgs/msg/TFMessage', .5),
    '/tf_static': ('tf2_msgs/msg/TFMessage', None),
    '/navigate_to_pose/_action/status': ('action_msgs/msg/GoalStatusArray', None),
    '/navigate_to_pose/_action/feedback': ('nav2_msgs/action/NavigateToPose_FeedbackMessage', None),
    '/evi/control_state': ('std_msgs/msg/String', .5),
    '/evi/safety_state': ('std_msgs/msg/String', .5),
    **{k: ('geometry_msgs/msg/Twist', None) for k in
       ('/cmd_vel_nav','/cmd_vel_manual','/cmd_vel_raw','/cmd_vel')}
}


class Stream:
    def __init__(self, limit):
        self.limit_s = limit
        self.count = 0
        self.first_s = self.last_s = None
        self.max_interval_s = 0.
        self.gap_open = False
        self.gaps = 0

    def poll(self, t):
        if (self.limit_s and self.count and not self.gap_open
                and t-self.last_s > self.limit_s):
            self.gap_open = True
            self.gaps += 1
            return 'gap'

    def receive(self, t):
        event = self.poll(t)
        recovered = self.gap_open
        if not self.count:
            self.first_s = t
        else:
            self.max_interval_s = max(self.max_interval_s, t-self.last_s)
        self.last_s = t
        self.count += 1
        self.gap_open = False
        return event, recovered


def record(folder, duration, prefix):
    import rclpy
    import rosbag2_py as bag
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    from nav2_msgs.action import NavigateToPose
    folder.mkdir(parents=True, exist_ok=False)
    if shutil.disk_usage(folder).free < 1024**3:
        raise RuntimeError('Less than 1 GiB free')
    rclpy.init()
    node = rclpy.create_node('evi_recorder', enable_rosout=False, start_parameter_services=False)
    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=str(folder/'bag'), storage_id='sqlite3'),
                bag.ConverterOptions('cdr','cdr'))
    streams = {}
    log = (folder/'events.jsonl').open('w', encoding='utf8')
    def event(key, kind, t, previous):
        print(json.dumps(dict(topic=key,event=kind,t_s=t,last_s=previous)),
              file=log,flush=True)

    def callback(key, data):
        now = time.monotonic_ns()-start
        t = now/1e9
        writer.write(key,data,epoch+now)
        state = streams[key]
        previous = state.last_s
        gap, recovered = state.receive(t)
        if gap:
            event(key,gap,t,previous)
        if recovered:
            event(key,'resumed',t,previous)

    for topic,(typ,limit) in TOPICS.items():
        key = prefix+topic
        streams[key] = Stream(limit)
        cls = NavigateToPose.Impl.FeedbackMessage if typ.endswith('_FeedbackMessage') else get_message(typ)
        qos = QoSProfile(depth=100,reliability=ReliabilityPolicy.BEST_EFFORT)
        if topic in ('/tf_static','/navigate_to_pose/_action/status'):
            qos = QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        writer.create_topic(bag.TopicMetadata(name=key,type=typ,serialization_format='cdr'))
        node.create_subscription(cls,key,lambda msg,k=key: callback(k,msg),qos,raw=True)

    start,epoch = time.monotonic_ns(),time.time_ns()
    reason = 'duration'
    next_check = 0.
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
            t = (time.monotonic_ns()-start)/1e9
            if t >= next_check:
                next_check = t+.05
                for key,state in streams.items():
                    gap = state.poll(t)
                    if gap:
                        event(key,gap,t,state.last_s)
                if shutil.disk_usage(folder).free < 1024**3:
                    reason = 'low_disk'
                    break
            if t >= duration:
                break
        else:
            reason = 'shutdown'
    except KeyboardInterrupt:
        reason = 'interrupt'
    except Exception:
        reason = 'error'
        raise
    finally:
        end = (time.monotonic_ns()-start)/1e9
        del writer
        for key,state in streams.items():
            if state.poll(end):
                event(key,'gap',end,state.last_s)
            state.tail_s = end-state.last_s if state.count else None
            state.status = 'never_seen' if not state.count else ('gap' if state.gap_open else 'observed')
        log.close()
        summary = dict(reason=reason,epoch_ns=epoch,elapsed_s=end,
                       topics={k:vars(v) for k,v in streams.items()})
        (folder/'summary.json').write_text(json.dumps(summary,indent=2))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder',type=Path)
    cli.add_argument('--seconds',type=int,default=120,choices=None)
    cli.add_argument('--prefix',default='')
    args=cli.parse_args()
    if not 1<=args.seconds<=1800:
        cli.error('duration must be 1..1800 seconds')
    record(args.folder,args.seconds,args.prefix.rstrip('/'))
