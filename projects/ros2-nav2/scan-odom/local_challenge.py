"""Offline test for a strong competing match. Never return or apply a new pose.

The map adapter supplies valid(poses) and project(poses, scan_xy). Use metres,
yaw in degrees and per-pose mean endpoint scores in [0, 1]. The caller must first
apply its normal validity and agreement gates. This test can only add rejections.
"""
import numpy as np


# The 5 cm map already tolerates endpoints two cells from occupied cells.
# Visit the whole 5 by 5 neighborhood, including diagonals and the center.
# A single invalid cell on a sparse ring must not hide a stronger neighbor.
_COARSE = np.array([(0., 0., 0.)]+[(.05*x, .05*y, 0.)
                                    for x in range(-2, 3) for y in range(-2, 3) if x or y]
                   + [(0., 0., -5.), (0., 0., 5.)])
_FINE = np.array([(x, y, a) for x in (-.025, 0., .025)
                  for y in (-.025, 0., .025) for a in (-1., 0., 1.)])
SCORE_GAP = .08  # exploratory, not a calibrated confidence or a safety limit


def _inputs(candidates, points):
    base = np.asarray(candidates, dtype=float)
    xy = np.asarray(points, dtype=float)
    if (base.ndim != 2 or base.shape[1] != 3 or not len(base)
            or xy.ndim != 2 or xy.shape[1] != 2 or not len(xy)
            or not np.isfinite(base).all() or not np.isfinite(xy).all()):
        raise ValueError('expected finite candidates and scan points')

    return base, xy


def competing_gain(model, candidates, points):
    """Return the largest observed score increase for each input candidate."""
    base, xy = _inputs(candidates, points)

    def evaluate(seeds, offsets):
        trials = (seeds[:, None, :]+offsets[None, :, :]).reshape(-1, 3)
        ok = np.asarray(model.valid(trials))
        if ok.shape != (len(trials),) or ok.dtype.kind != 'b':
            raise ValueError('invalid candidate mask')
        scores = np.full(len(trials), -1.)
        if ok.any():
            sample = np.asarray(model.project(trials[ok], xy), dtype=float)
            if (sample.shape != (int(ok.sum()),) or not np.isfinite(sample).all()
                    or (sample < 0.).any() or (sample > 1.).any()):
                raise ValueError('invalid endpoint score')
            scores[ok] = sample
        return scores.reshape(len(base), -1)

    coarse = evaluate(base, _COARSE)
    if (coarse[:, 0] < 0.).any():
        raise ValueError('candidate was not in a valid cell')
    best = base+_COARSE[coarse.argmax(axis=1)]
    fine = evaluate(best, _FINE)
    return np.maximum(coarse.max(axis=1), fine.max(axis=1))-coarse[:, 0]


def screen(model, candidates, points, min_agreement):
    """Return both masks for auditing. The distance mode returns distances in cells."""
    base, xy = _inputs(candidates, points)
    if not 0 < min_agreement <= 1.:
        raise ValueError('invalid agreement threshold')
    dist = np.asarray(model.project(base, xy, True))
    valid = np.asarray(model.valid(base))
    if (dist.shape != (len(base), len(xy)) or not np.isfinite(dist).all()
            or (dist < 0.).any() or valid.shape != (len(base),) or valid.dtype.kind != 'b'):
        raise ValueError('invalid map response')
    original = valid & ((dist <= 2).mean(axis=1) >= min_agreement)
    retained = original.copy()
    if original.any():
        gain = competing_gain(model, base[original], xy)
        retained[original] = gain < SCORE_GAP
    return original, retained
