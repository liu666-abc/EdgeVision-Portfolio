"""Forward-only corridor patrol. No ROS dependencies or automatic retries."""
from math import hypot

POINTS = {'A': 1.0, 'B': 1.8, 'C': 2.6}
ORDER = tuple(POINTS)
DWELL = 2.0


class Patrol:
    def __init__(self):
        self.phase = 'IDLE'
        self.index = 0
        self.stops = []
        self.reason = ''
        self.owner = ''

    @property
    def active(self):
        return self.phase in ('DISPATCH', 'TRAVEL', 'DWELL')

    def state(self):
        return dict(phase=self.phase, point=ORDER[self.index], stops=self.stops,
                    reason=self.reason, owner=self.owner)

    def begin(self, owner, revision, now):
        if self.active:
            raise ValueError('patrol active')
        self.__init__()
        self.dispatch(owner, revision, now)

    def dispatch(self, owner, revision, now):
        self.owner = owner
        self.previous = revision
        self.phase = 'DISPATCH'
        self.deadline = now + 3.

    def end(self, reason):
        self.reason = reason
        self.phase = 'CANCELED' if reason == 'cancel' else 'ABORTED'

    def tick(self, now, task, pose, live):
        if not self.active:
            return
        if not task or pose is None:
            return self.end('offline')
        if self.phase == 'DISPATCH':
            if now >= self.deadline:
                return self.end('timeout')
            if task['revision'] == self.previous:
                return
            self.phase = 'TRAVEL'
        if task['id'] != self.owner:
            return self.end('ownership')
        if task['phase'] in ('FAILED', 'ABORTED', 'CANCELED'):
            return self.end('task')
        if task['phase'] != 'SUCCEEDED':
            if self.phase == 'DWELL':
                self.end('changed')
            return
        point = ORDER[self.index]
        error = hypot(pose[0]-POINTS[point], pose[1])
        if not (live and task['ready'] and task['stopped'] and error <= .15):
            return self.end('stop')
        if self.phase != 'DWELL':
            self.phase = 'DWELL'
            self.since = now
            self.revision = task['revision']
            self.last = now
        if self.revision != task['revision'] or now-self.last > .5:
            return self.end('gap')
        self.last = now
        if now-self.since < DWELL:
            return
        self.stops.append(dict(point=point, dwell_s=round(now-self.since, 3),
                               error_m=round(error, 4), task=self.owner))
        if self.index == len(ORDER)-1:
            self.phase = 'DONE'
            return
        self.index += 1
        return ORDER[self.index]
