"""Small synthetic examples. No recorded scenes, middleware or hardware needed."""
import unittest

import numpy as np

from local_challenge import competing_gain, screen


class Corridor:
    """Two parallel walls and a perpendicular end wall. One grid cell is 5 cm."""
    def valid(self, poses):
        x, y = poses[:, :2].T
        return (abs(y) < 1.) & (x < 2.)

    def project(self, poses, xy, distances=False):
        angle = np.radians(poses[:, 2:3])
        c, s = np.cos(angle), np.sin(angle)
        x = poses[:, :1] + c*xy[:, 0] - s*xy[:, 1]
        y = poses[:, 1:2] + s*xy[:, 0] + c*xy[:, 1]
        cells = np.minimum(abs(abs(y)-1.), abs(x-2.))/.05
        if distances:
            return cells
        return np.exp(-.5*(cells/1.25)**2).mean(axis=1)


class TestChallenge(unittest.TestCase):
    def setUp(self):
        self.map = Corridor()
        side = np.linspace(-1., 1., 35)
        self.walls = np.column_stack((np.tile(side, 2), np.repeat([1., -1.], 35)))
        end = np.column_stack((np.full(30, 2.), np.linspace(-.7, .7, 30)))
        self.scan = np.vstack((self.walls, end))
        self.candidates = np.array([[0., 0., 0.], [-.15, 0., 0.], [0., .2, 0.]])

    def test_end_wall_disambiguates_forward_error(self):
        original, kept = screen(self.map, self.candidates, self.scan, .55)
        np.testing.assert_array_equal(original, [True, True, False])
        np.testing.assert_array_equal(kept, [True, False, False])

    def test_parallel_walls_only_are_ambiguous(self):
        # Translating parallel to the walls is unobservable without the end wall.
        original, kept = screen(self.map, self.candidates[:2], self.walls, .55)
        self.assertTrue(original.all() and kept.all())
        np.testing.assert_allclose(competing_gain(self.map, self.candidates[:2], self.walls), 0.)

    def test_never_resurrect_an_invalid_cell(self):
        model = Corridor()
        model.valid = lambda poses: np.zeros(len(poses), bool)
        original, kept = screen(model, self.candidates, self.scan, .55)
        self.assertFalse(original.any() or kept.any())
        with self.assertRaisesRegex(ValueError, 'valid cell'):
            competing_gain(model, self.candidates, self.scan)

    def test_validity_and_high_threshold_do_not_change(self):
        scan, poses = self.scan.copy(), self.candidates.copy()
        original, kept = screen(self.map, poses, scan, .95)
        np.testing.assert_array_equal(original, [True, False, False])
        self.assertTrue(np.all(~kept | original))
        np.testing.assert_array_equal(scan, self.scan)
        np.testing.assert_array_equal(poses, self.candidates)

    def test_far_or_invalid_competitor_does_not_disqualify(self):
        model = Corridor()
        model.valid = lambda p: np.linalg.norm(p[:, :2]-[-.15, 0.], axis=1) < .001
        _, kept = screen(model, self.candidates[1:2], self.scan, .55)
        self.assertTrue(kept[0])

    def test_bad_inputs_are_not_matches(self):
        for pts in ([], [[0., np.nan]], [[0., 0., 0.]]):
            with self.subTest(points=pts), self.assertRaises(ValueError):
                screen(self.map, self.candidates, pts, .55)
        with self.assertRaises(ValueError):
            screen(self.map, self.candidates, self.scan, float('nan'))
        self.map.project = lambda p, xy, distances=False: np.full(len(p), np.nan)
        with self.assertRaisesRegex(ValueError, 'score'):
            competing_gain(self.map, self.candidates, self.scan)
        with self.assertRaisesRegex(ValueError, 'response'):
            screen(self.map, self.candidates, self.scan, .55)


if __name__ == '__main__':
    unittest.main()
