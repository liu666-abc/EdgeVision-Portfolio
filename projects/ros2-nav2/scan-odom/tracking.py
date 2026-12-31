"""Offline excerpt of the pose checks used before and after a Nav2 plan request.

Distances in metres, headings in degrees, time in seconds on one monotonic clock.
The supplied source.read() must call verify() before handing off a state.
Only the standard library is needed for the accompanying synthetic tests.
"""
import hashlib
import json
import math
import uuid


def grid_id(grid):
    raw = json.dumps(grid, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(raw.encode()).hexdigest()


# Preview only. These thresholds are not proof of physical standstill.
SETTLE_S = 1.5
MAX_SHIFT_M = .01
MAX_TURN_DEG = 1.


class PositionWindow:
    """Expire a candidate even if the browser misses an excursion and return."""
    def __init__(self, grid):
        self.map_id = grid_id(grid)
        self.session = uuid.uuid4().hex
        self.number = 0
        self.reference = None

    def update(self, seen, transform, pose):
        ref = self.reference
        if (ref is None or not 0 < seen-self.previous <= .45
                or transform < self.transform or seen-self.transform > 1.8
                or math.dist(pose[:2], ref[:2]) > MAX_SHIFT_M
                or abs(math.remainder(pose[2]-ref[2], 360.)) > MAX_TURN_DEG):
            self.reference = tuple(pose)
            self.since = seen
            self.number += 1
        self.previous, self.transform = seen, transform
        return dict(settleSeconds=SETTLE_S, mapId=self.map_id, window=f'{self.session}-{self.number}',
                    steady=seen-self.since >= SETTLE_S, sampled=seen, transformed=transform)


def verify(data, expected, mode, now):
    # Both programs run on the same board and share its monotonic clock.
    if data.get('mode') != mode:
        return dict(status='wrong_mode')
    if data.get('status') != 'tracking':
        return dict(status=data.get('status', 'offline'))
    if data.get('mapId') != expected:
        return dict(status='wrong_map')
    age, tf_age = now-data['sampled'], now-data['transformed']
    if not 0 <= age < .45:
        return dict(status='stale')
    if not 0 <= tf_age < 1.8:
        return dict(status='lost')
    if (not data.get('window') or len(data['pose']) != 3
            or not all(map(math.isfinite, data['pose']))):
        return dict(status='invalid')
    return dict(data, age=math.ceil(age*1000), fixAge=math.ceil(tf_age*1000))


def current(data, window):
    return (data.get('status') == 'tracking' and data.get('steady') is True
            and bool(window) and data.get('window') == window)


def with_position(source, window, route):
    before = source.read()
    if not current(before, window):
        return dict(error='定位已变化或未稳定，请重新选点')
    answer = route(before['pose'])
    after = source.read()
    if not current(after, window) or after['frames'] < before['frames']:
        return dict(error='规划期间起点已失效，请重新选点')
    return dict(answer, start=before['pose'], frame=before['frames'], window=window)
