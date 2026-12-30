"""Conservative center-to-box clearance for the simulated corridor."""
import math


def evaluate(track, plans):
    def distance(x, y):
        return math.hypot(max(abs(x-1.35)-.05, 0), max(abs(y)-.12, 0))

    gap = min(distance(x, y) for _, x, y, _ in track)
    crossing = [y for _, x, y, _ in track if 1.30 <= x <= 1.40]
    offsets = [min((abs(y) for x, y in path if abs(x-1.35)<.10), default=None)
               for path in plans]
    changed = (bool(offsets) and offsets[0] is not None and offsets[0]<.12
               and any(v is not None and v>.34 for v in offsets[1:]))
    return dict(center_gap_m=gap, plan_offsets_m=offsets,
                crossing_y_m=crossing[0] if crossing else None,
                bypassed=bool(changed and crossing and gap>.22 and track[-1][1]>1.40))
