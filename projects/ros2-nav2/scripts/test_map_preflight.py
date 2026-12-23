import tempfile
import unittest
from pathlib import Path

import yaml
from map_preflight import check


class Preflight(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.m = root/'map.yaml'
        self.cfg = root/'params.yaml'
        self.image = root/'map.pgm'
        self.image.write_bytes(b'P5\n# test\n3 1\n255\n'+bytes([0,205,254]))

    def run_case(self, free=.15, track=True, allow=False):
        self.m.write_text(yaml.safe_dump(dict(mode='trinary', negate=0, resolution=.05,
            origin=[0,0,0], free_thresh=free, occupied_thresh=.65, image=self.image.name)))
        self.cfg.write_text(yaml.safe_dump(dict(
            global_costmap=dict(global_costmap=dict(ros__parameters=dict(track_unknown_space=track))),
            planner_server=dict(ros__parameters=dict(planner_plugins=['GridBased'],
                                GridBased=dict(allow_unknown=allow))))))
        return check(self.m,self.cfg)

    def test_correct(self):
        result = self.run_case()
        self.assertFalse(result['errors'])
        self.assertEqual(result['counts'], dict(free=1, occupied=1, unknown=1))

    def test_gray(self):
        self.assertIn('gray 205', self.run_case(.25)['errors'][0])

    def test_track(self):
        self.assertTrue(self.run_case(track=False)['errors'])

    def test_allow(self):
        self.assertTrue(self.run_case(allow=True)['errors'])

    def test_order(self):
        with self.assertRaises(ValueError):
            self.run_case(.7)

    def test_truncated(self):
        self.image.write_bytes(self.image.read_bytes()[:-1])
        with self.assertRaises(ValueError):
            self.run_case()

    def test_pixel_separator(self):
        self.image.write_bytes(b'P5\n3 1\n255\n'+bytes([10,205,254]))
        self.assertEqual(self.run_case()['histogram'][10],1)


if __name__ == '__main__':
    unittest.main()
