"""Offline excerpt of the pose checks used before and after a Nav2 plan request.

Distances in metres, headings in degrees, time in seconds on one monotonic clock.
The supplied source.read(since=None) must verify the current pose first.
When since is set, missed contains intervening same-window map-frame scans.
No ROS node, network connection, controller or physical measurements are started.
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


# Match the preview's circular footprint (24 cm plus the 5 mm planning allowance).
# Points are actual map-frame returns, not occupied grid cell centres.
SCAN_RADIUS_M = .245
MAX_HISTORY = 4


def scan_error(scan, start, points, goal):
    """Check the full polyline, including the short connectors at both ends."""
    samples = scan.get('points')
    if scan.get('poseOnly') is True:
        if scan.get('mode') == 'recording' and samples == []:
            return None
        return '雷达数据模式异常'
    if not isinstance(samples, list) or not samples:
        return '缺少雷达点'

    def pair(p):
        return (isinstance(p, (list, tuple)) and len(p) == 2
                and all(type(v) in (int, float) and math.isfinite(v) for v in p))

    if not all(map(pair, samples)):
        return '雷达点无效'
    path = [scan['pose'][:2], start[:2], *points, goal]
    if len(points) < 2 or not all(map(pair, path)):
        return '路径点无效'
    radius = SCAN_RADIUS_M + 1e-12  # Include tangency after floating-point subtraction.
    for (x, y), (end_x, end_y) in zip(path, path[1:]):
        dx, dy = end_x-x, end_y-y
        length_sq = dx*dx + dy*dy
        low, high = min(x, end_x)-radius, max(x, end_x)+radius
        bottom, top = min(y, end_y)-radius, max(y, end_y)+radius
        for px, py in samples:
            if not (low <= px <= high and bottom <= py <= top):
                continue
            u, v = px-x, py-y
            t = min(1., max(0., (u*dx+v*dy)/length_sq)) if length_sq else 0.
            if (u-t*dx)**2 + (v-t*dy)**2 <= radius*radius:
                return '雷达点进入路径范围'
    return None


def with_position(source, window, route, goal):
    before = source.read()
    if not current(before, window):
        return dict(error='定位已变化或未稳定，请重新选点')
    answer = route(before['pose'])
    after = source.read(since=before['frames'])
    if not current(after, window) or after['frames'] < before['frames']:
        return dict(error='规划期间起点已失效，请重新选点')
    if 'error' in answer:
        return answer
    if before.get('poseOnly', False) != after.get('poseOnly', False):
        return dict(error='规划期间数据来源已变化')
    missed = after.get('missed', [])
    count = max(0, after['frames']-before['frames']-1)
    if (not isinstance(missed, list) or len(missed) != count or count > MAX_HISTORY
            or any(s.get('frames') != before['frames']+i or
                   s.get('poseOnly', False) != before.get('poseOnly', False)
                   for i, s in enumerate(missed, start=1))):
        return dict(error='规划期间扫描不连续，请重新计算')
    for state in (before, *missed, after):
        error = scan_error(state, before['pose'], answer['points'], goal)
        if error:
            return dict(error=error, rejectedFrame=state['frames'])
    return dict(answer, start=before['pose'], frame=before['frames'], window=window,
                checkedFrame=after['frames'], poseOnly=after.get('poseOnly', False))
