"""No hardware, map files, or ROS installation required."""
import unittest
import numpy as np
from laser import track


def room(x, y, yaw):
    beam = np.linspace(-np.pi, np.pi, 540, endpoint=False) + yaw
    dx, dy = np.cos(beam), np.sin(beam)
    with np.errstate(divide="ignore"):
        return np.minimum(np.where(dx > 0, 2.-x, -1.-x) / dx,
                          np.where(dy > 0, 1.4-y, -1.2-y) / dy)


class TestOdometry(unittest.TestCase):
    def setUp(self):
        self.meta = np.array([[i*.1, i*1e8, -np.pi, np.pi/270, .16, 8.] for i in range(16)])
        self.scans = np.array([room(.012*i, -.003*i, .006*i) for i in range(16)])

    def test_motion(self):
        poses = track(self.meta, self.scans)
        np.testing.assert_allclose(poses[-1], [.18, -.045, .09], atol=.004)

    def test_still(self):
        self.scans[:] = self.scans[0]
        np.testing.assert_allclose(track(self.meta, self.scans), 0, atol=1e-8)

    def test_missing_returns(self):
        self.scans[4, :] = np.nan
        with self.assertRaisesRegex(ValueError, 'insufficient returns'):
            track(self.meta, self.scans)

    def test_gap(self):
        for delay in (-1e8, 2e8):
            m = self.meta.copy()
            m[5, 1] += delay
            with self.assertRaisesRegex(ValueError, 'gap'):
                track(m, self.scans)

    def test_single_wall(self):
        c = np.cos(np.linspace(-np.pi, np.pi, 540, endpoint=False))
        self.scans[:] = np.where(c > .5, 1./c, np.inf)
        with self.assertRaisesRegex(ValueError, 'degenerate'):
            track(self.meta, self.scans)

    def test_sudden_change(self):
        self.scans[1] = room(.5, .4, .45)
        with self.assertRaises(ValueError):
            track(self.meta, self.scans)


if __name__ == '__main__':
    unittest.main()
