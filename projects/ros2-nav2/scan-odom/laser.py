"""Point-to-line scan odometry for slow 360 degree indoor recordings. SI units."""
import math
import numpy as np


def rotate(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    return points @ np.array([[c, s], [-s, c]])


def cloud(ranges, geometry):
    start, inc, lo, hi = geometry
    r = np.asarray(ranges, dtype=float)
    if (r.ndim != 1 or not np.isfinite(geometry).all() or lo >= hi
            or abs(inc * len(r) - math.tau) > .02):
        raise ValueError("unexpected scan geometry")
    a = start + inc * np.arange(len(r))
    valid = np.isfinite(r) & (r >= max(.16, lo)) & (r <= min(8., hi))
    if valid.sum() < 120:
        raise ValueError("insufficient returns")
    pts = np.column_stack((np.cos(a), np.sin(a))) * np.where(valid, r, 0.)[:, None]
    return pts, valid


def reference(pts, valid):
    left, right = np.roll(pts, 1, axis=0), np.roll(pts, -1, axis=0)
    chord = right - left
    length = np.linalg.norm(chord, axis=1)
    usable = (valid & np.roll(valid, 1) & np.roll(valid, -1)
              & (length > .006) & (length < .23)
              & (np.linalg.norm(left + right - 2 * pts, axis=1) < .045))
    if usable.sum() < 100:
        raise ValueError("insufficient local surfaces")
    normal = np.column_stack((-chord[:, 1], chord[:, 0])) / np.maximum(length[:, None], 1e-8)
    return pts, normal, usable


def align(ref, src, start, inc, guess):
    pts, normals, usable = ref
    pose = guess.copy()
    for _ in range(12):
        q = rotate(src, pose[2]) + pose[:2]
        # Search locally in bearing after transforming into the reference frame.
        center = np.rint((np.arctan2(q[:, 1], q[:, 0]) - start) / inc).astype(int)
        idx = (center[:, None] + np.arange(-3, 4)) % len(pts)
        d2 = ((pts[idx] - q[:, None, :]) ** 2).sum(axis=2)
        d2[~usable[idx]] = np.inf
        rows, best = np.arange(len(src)), d2.argmin(axis=1)
        keep = d2[rows, best] < .07 ** 2
        if keep.sum() < max(90, .45 * len(src)):
            raise ValueError("low overlap")
        j = idx[rows, best][keep]
        n, p = normals[j], q[keep]
        err = (n * (p - pts[j])).sum(axis=1)
        jac = np.column_stack((n, p[:, 0] * n[:, 1] - p[:, 1] * n[:, 0]))
        weight = 1 / (1 + (err / .015) ** 2)
        h = jac.T @ (jac * weight[:, None])
        if np.linalg.cond(h) > 150:
            raise ValueError("degenerate geometry")
        step = np.linalg.solve(h, -(jac.T @ (err * weight)))
        pose[:2] = rotate(pose[:2], step[2]) + step[:2]
        pose[2] += step[2]
        if np.linalg.norm(step) < .0001:
            break
    if np.linalg.norm(step) > .002 or np.median(abs(err)) > .018:
        raise ValueError("unstable registration")
    return pose


def track(meta, ranges, key_distance=.04):
    if len(meta) != len(ranges) or len(meta) < 2:
        raise ValueError("incomplete recording")
    history = []
    for i, (m, r) in enumerate(zip(meta, ranges)):
        if not np.isfinite(m).all():
            raise ValueError("invalid metadata")
        if i and not 0 < (m[1] - meta[i-1, 1]) * 1e-9 <= .25:
            raise ValueError("scan timestamp gap")
        xy, mask = cloud(r, m[2:])
        if not i:
            ref = reference(xy, mask)
            base = local = global_pose = np.zeros(3)
        else:
            if len(xy) != len(ref[0]) or not np.allclose(m[2:], meta[0, 2:]):
                raise ValueError("geometry changed")
            local = align(ref, xy[mask], m[2], m[3], local)
            global_pose = base + np.r_[rotate(local[:2], base[2]), local[2]]
            change = global_pose - history[-1]
            if np.linalg.norm(change[:2]) > .045 or abs(change[2]) > .06:
                raise ValueError("large interscan jump")
            if np.linalg.norm(local[:2]) >= key_distance or abs(local[2]) > .06:
                base, local, ref = global_pose, np.zeros(3), reference(xy, mask)
        history.append(global_pose)
    return np.array(history)
