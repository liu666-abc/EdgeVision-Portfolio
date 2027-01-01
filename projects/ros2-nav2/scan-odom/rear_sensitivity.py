"""Offline sensitivity of relative laser odometry. No map or live inputs.

Always retain the complete scan as baseline. Modifications are isolated copies,
never used for obstacle checking, navigation, or any map acceptance decision.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from laser import track


def sector_mask(geometry, length, half_angle):
    if not 0 < half_angle <= 90:
        raise ValueError('expected rear half-angle in (0, 90]')
    angles = geometry[0] + np.arange(length)*geometry[1]
    return np.cos(angles) < -math.cos(math.radians(half_angle))


def compare_paths(meta, raw):
    if (raw.ndim != 2 or len(raw) < 2 or meta.shape != (len(raw), 6)
            or not np.all(meta[:, 2:] == meta[0, 2:])):
        raise ValueError('expected fixed geometry')
    path = track(meta, raw)
    rear = sector_mask(meta[0, 2:], raw.shape[1], 30)

    def measure(copy):
        other = track(meta, copy)
        delta = 1000*np.linalg.norm(path[:, :2]-other[:, :2], axis=1)
        angle = np.rad2deg(other[:, 2]-path[:, 2])
        return dict(displacement_mm=round(float(np.linalg.norm(other[-1, :2]))*1000, 3),
                    endpoint_delta_mm=round(float(delta[-1]), 3),
                    max_delta_mm=round(float(delta.max()), 3),
                    max_heading_delta_deg=round(float(abs((angle+180)%360-180).max()), 4))

    # Missing beams and persistent near returns are distinct perturbations.
    masked = np.where(rear, np.inf, raw)
    curtain = np.where(rear, np.minimum(raw, .35), raw)
    return dict(diagnostic_only=True, frames=len(raw),
                displacement_mm=round(float(np.linalg.norm(path[-1, :2]))*1000, 3),
                missing_rear=measure(masked), synthetic_rear_35cm=measure(curtain))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    args = parser.parse_args()
    with np.load(args.recording, allow_pickle=False) as source:
        print(json.dumps(compare_paths(source['meta'], source['ranges']),
                         indent=2, allow_nan=False))
