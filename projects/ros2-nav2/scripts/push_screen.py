"""Offline consistency check for a short, straight, forward hand push.

Inputs: signed channel travel in metres (estimated from v +/- 0.081*w),
forward lidar displacement in metres and change in heading in degrees.
The limits below are experimental review criteria for this fixture only.
"""
from math import degrees, isfinite
import unittest


def screen(left, right, forward, yaw_deg, *, reliable=True):
    if not reliable or not all(map(isfinite, (left, right, forward, yaw_deg))):
        return "insufficient evidence"
    if not 0.15 <= forward <= 0.50 or abs(yaw_deg) > 5:
        return "outside straight-push test"
    delta = degrees((right - left) / 0.162) - yaw_deg
    # No angle wrapping: multiple predicted spins during this short push also fail.
    if abs(delta) > 10 or max(abs(left - forward), abs(right - forward)) > 0.06:
        return "reject odometry"
    return "consistent on this push"


class TestPush(unittest.TestCase):
    def test_observed_summary(self):
        self.assertEqual(screen(.25684, -.00236, .2757, -.75), "reject odometry")
        self.assertEqual(screen(.24431, -.00302, .2604, 1.75), "reject odometry")

    def test_synthetic(self):
        self.assertEqual(screen(.28, .279, .28, 0), "consistent on this push")
        for pair in ((0, .28), (.28, 0), (.14, .14), (.30, .26)):
            self.assertEqual(screen(*pair, .28, 0), "reject odometry")
        self.assertEqual(screen(.27, .27, .27, 12), "outside straight-push test")
        self.assertEqual(screen(.27, .27, .27, 0, reliable=False), "insufficient evidence")
        self.assertEqual(screen(.27, float('nan'), .27, 0), "insufficient evidence")


if __name__ == '__main__':
    unittest.main()
