"""Synthetic tests. No robot, map or original capture required."""
import unittest
import numpy as np

from rear_sensitivity import compare_paths, sector_mask
from test_laser import room


class RearTests(unittest.TestCase):
    def setUp(self):
        self.meta = np.array([[i*.1, i*1e8, -np.pi, np.pi/270, .16, 8.] for i in range(16)])
        self.raw = np.array([room(.01*i, 0., 0.) for i in range(16)])

    def test_rolling_and_input_preservation(self):
        original = self.raw.copy()
        result = compare_paths(self.meta, self.raw)
        np.testing.assert_array_equal(original, self.raw)
        self.assertTrue(result['diagnostic_only'])
        self.assertNotIn('pose', result)
        self.assertAlmostEqual(result['displacement_mm'], 150., delta=3.)
        self.assertLess(result['missing_rear']['endpoint_delta_mm'], 3.)
        self.assertGreater(result['synthetic_rear_35cm']['endpoint_delta_mm'], 3.)

    def test_person_approaches_stationary_robot(self):
        self.raw[:] = self.raw[0]
        mask = sector_mask(self.meta[0, 2:], 540, 15)
        self.raw[5:10, mask] = .65
        self.raw[10:, mask] = .35
        report = compare_paths(self.meta, self.raw)
        self.assertLess(report['displacement_mm'], 2.)
        self.assertLess(report['missing_rear']['max_delta_mm'], 2.)

    def test_stops_on_invalid_data(self):
        for field in [1, 3]:
            meta = self.meta.copy()
            meta[5, field] = 0
            with self.assertRaises(ValueError):
                compare_paths(meta, self.raw)
        self.raw[3] = np.nan
        with self.assertRaisesRegex(ValueError, 'returns'):
            compare_paths(self.meta, self.raw)


if __name__ == '__main__':
    unittest.main()
