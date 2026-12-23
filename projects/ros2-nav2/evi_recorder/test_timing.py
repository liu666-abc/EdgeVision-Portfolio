import unittest
from record import Stream


class Timing(unittest.TestCase):
    def test_never(self):
        s = Stream(.3)
        self.assertIsNone(s.poll(60))
        self.assertIsNone(s.last_s)

    def test_boundary(self):
        s = Stream(.3)
        s.receive(0)
        self.assertIsNone(s.poll(.3))
        self.assertEqual(s.poll(.301),'gap')

    def test_late_poll(self):
        s = Stream(3.)
        s.receive(1)
        self.assertEqual(s.receive(10.11),('gap',True))
        self.assertAlmostEqual(s.max_interval_s,9.11)

    def test_once_per_gap(self):
        s = Stream(.5)
        s.receive(0)
        self.assertEqual(s.poll(1),'gap')
        self.assertIsNone(s.poll(2))
        self.assertEqual(s.receive(3),(None,True))
        self.assertEqual(s.gaps,1)
        self.assertFalse(s.gap_open)

    def test_static(self):
        s = Stream(None)
        s.receive(0)
        self.assertIsNone(s.poll(1800))


if __name__=='__main__':
    unittest.main()
